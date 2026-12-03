/**
 * @file  app_task.c
 * @brief 四态状态机 + 周期调度 + 协议命令分发
 *
 * ==========================================================================
 * 这一层负责什么
 * ==========================================================================
 * "任务与行为层"：把协议层解出来的帧翻译成动作，把机械臂的状态翻译成上报帧。
 * 它不碰寄存器（那是 bsp 层），也不碰 CRC（那是 components 层）。
 *
 * ==========================================================================
 * 调度模型
 * ==========================================================================
 * 整个工程只有一个时间基准：TIM3 的 1ms 中断（bsp_time.c）。
 * App_Loop() 在主循环里被不停地调用，每次检查"距上次执行过了多久"：
 *
 *   200Hz（5ms）   Arm_Update()      插补一步，写 PWM          ← 任务书 T2 要求 ≥200Hz
 *   50Hz（20ms）   App_ReportStatus() 发 0x10 状态帧           ← 协议建议 20~50Hz
 *   1Hz（500ms 翻转）LED 闪烁                                  ← 任务书 T0
 *   每圈           收字节、取帧、按键消抖
 *
 * 用"时间差 >= 周期"而不是"计数器取模"，好处是：主循环偶尔被 USB 中断拖住时，
 * 下一次会立刻补上，不会像计数器那样永久丢拍。
 *
 * ==========================================================================
 * 状态迁移
 * ==========================================================================
 *       上电
 *        |
 *        v
 *   +---------+  回零完成   +----------+  0x21=0/1 或按键  +--------+
 *   | RETURN  |------------>| MANUAL   |<------------------>| AUTO   |
 *   +---------+             +----------+                    +--------+
 *        |                       |                              |
 *        | 0x22=1 / I2C 故障      | 0x22=1 / I2C 故障            | 0x22=1 / I2C 故障
 *        +-----------------------+--------------+---------------+
 *                                              v
 *                                        +-----------+
 *                                        |  FAULT    |  只能 0x21=3 复位
 *                                        +-----------+
 *
 * 两个容易搞错的点：
 *  1. 0x21 的载荷 3 是"清除故障"命令，不是第四个状态；
 *  2. "3 秒没收到指令/心跳"只置 bit5 并保持姿态，**不进 FAULT**（任务书第 6 节）。
 *     进 FAULT 的只有两件事：急停 0x22，或 I2C 传感器失效。
 */
#include "app_task.h"

#include "arm.h"
#include "bsp_time.h"
#include "bsp_usb.h"
#include "main.h"
#include "protocol.h"

#if (APP_HAS_IMU == 1)
#include "i2c.h"
#include "mpu6050.h"
#endif

#if (APP_HAS_USART == 1)
#include "bsp_uart.h"
#include "usart.h"
#endif

/* ==========================================================================
 * 上位机角度约定 vs 本工程内部约定
 * ==========================================================================
 * 上位机 ArmHost V1.1 的关节范围（见 data/arm.config.json）：
 *   q1 底座  -180 ~ +180      q2 肩  0 ~ +180
 *   q3 肘     0 ~ +180        q4 夹爪 0 ~  +90
 * 本工程内部统一用 -90 ~ +90：0° 是装配零位，正负对称，软限位和插补都好写。
 *
 * 所以肩、肘在收发时要平移 90°：
 *   host 0°   <-> internal -90°      host 90° <-> internal 0°（装配零位）
 *   host 180° <-> internal +90°
 * 底座（±180）和夹爪（0~90）两边约定一致，直接透传。
 *
 * 注意：这里只做"数值坐标系平移"，舵机装反（镜像）是另一件事，在 bsp/arm.c 的
 * 标定表 dir 列里。两件事混在一起，以后换舵机或换上位机就会互相牵连。
 * ========================================================================== */
#define HOST_ANGLE_OFFSET_01DEG   900

/**
 * @brief 判断某个关节是否需要做上位机坐标平移
 * @param joint 关节编号（ArmJoint）
 * @return true = 需要平移 90°（肩、肘）
 *
 * 单独抽出来，是为了让收发两个方向共用同一份判断，
 * 避免"发的时候平移了、收的时候忘了"这种不对称的 bug。
 */
static bool App_JointUsesHostOffset(uint8_t joint)
{
    return (joint == (uint8_t)ARM_JOINT_SHOULDER) || (joint == (uint8_t)ARM_JOINT_ELBOW);
}

/**
 * @brief 上位机坐标 -> 内部坐标
 * @param q 四轴角度数组，原地修改
 *
 * 只对肩、肘减 900（90.0°）。底座和夹爪两边约定一致，原值返回。
 */
static void App_HostToInternal(int16_t q[ARM_JOINT_COUNT])
{
    for (uint8_t i = 0U; i < (uint8_t)ARM_JOINT_COUNT; i++) {
        if (App_JointUsesHostOffset(i)) {
            q[i] = (int16_t)(q[i] - HOST_ANGLE_OFFSET_01DEG);
        }
    }
}

/**
 * @brief 内部坐标 -> 上位机坐标（App_HostToInternal 的反函数）
 * @param joint     关节编号
 * @param angle_01deg 内部角度
 * @return 上位机角度
 *
 * 必须和 App_HostToInternal 严格对称，否则上位机屏幕上机械臂会越画越偏。
 */
static int16_t App_InternalToHost(uint8_t joint, int16_t angle_01deg)
{
    if (App_JointUsesHostOffset(joint)) {
        return (int16_t)(angle_01deg + HOST_ANGLE_OFFSET_01DEG);
    }
    return angle_01deg;
}

/* ---------------- 状态与命令 ---------------- */

/* 系统状态机。注意这四个值不代表协议里的 0x21 载荷，两者只是恰好都有 4 个 */
typedef enum {
    SYS_STATE_MANUAL = 0,   /* 手动：接受 0x20 目标，按键可切到自动 */
    SYS_STATE_AUTO   = 1,   /* 自动：同样接受 0x20，状态帧 bit0 置 1 */
    SYS_STATE_RETURN = 2,   /* 回零：正在走向零位，期间不接受新目标 */
    SYS_STATE_FAULT  = 3    /* 故障：停止输出，只能 0x21=3 退出 */
} SysState;

/* 0x21 载荷取值（任务书 4.3）。注意第 4 个是"命令"，不是状态 */
typedef enum {
    MODE_CMD_MANUAL      = 0,
    MODE_CMD_AUTO        = 1,
    MODE_CMD_RETURN      = 2,
    MODE_CMD_CLEAR_FAULT = 3
} ModeCmd;

/* 状态位定义（任务书附件一 4.1），与状态帧第 19 字节对应 */
#define ST_AUTO          0x01U   /* bit0 1=自动 */
#define ST_HOMING        0x02U   /* bit1 1=正在回零 */
#define ST_FAULT         0x04U   /* bit2 1=故障态 */
#define ST_MOVING        0x08U   /* bit3 1=正在运动 */
#define ST_IMU_FAULT     0x10U   /* bit4 1=I2C 传感器失效 */
#define ST_CMD_TIMEOUT   0x20U   /* bit5 1=指令/心跳超时 */

/* ---------------- 运行状态 ---------------- */

/* 状态机与节拍 */
static SysState s_state;             /* 当前系统状态 */
static uint32_t s_last_ctrl_ms;      /* 上次执行 200Hz 任务的时刻 */
static uint32_t s_last_report_ms;    /* 上次上报状态帧的时刻 */
static uint32_t s_last_blink_ms;     /* 上次翻转 LED 的时刻 */
static bool     s_led_on;            /* LED 当前亮灭 */
static bool     s_led_enabled;       /* 按键翻转的 LED 使能（T0） */

/* 超时判断相关 */
static uint32_t s_last_target_ms;    /* 上次收到 0x20 的时刻 */
static uint32_t s_last_beat_ms;      /* 上次收到 0x23 的时刻 */
static bool     s_have_target;       /* 收到过 0x20 才开始判指令超时 */
static bool     s_have_beat;         /* 收到过 0x23 才开始判心跳超时 */
static bool     s_timed_out;         /* 当前是否处于超时保持状态 */
static bool     s_imu_fault;         /* I2C 传感器是否失效（T4 用） */
static int16_t  s_pitch_01deg;       /* 末端俯仰角，没传感器时恒为 0 */

#if (APP_HAS_IMU == 1)
static bool     s_calib_pending;     /* 已收到 0x33，等校准结束后回 0x01 */
#endif

/* 两条链路各一个解析器实例：
 *   USB   —— 上位机
 *   UART  —— A2 控制盒（USART2）
 * 两路字节同时到达时各自独立同步，不会互相踩状态机。 */
static ProtoCtx s_ctx_usb;
static ProtoCtx s_ctx_uart;

/* 按键消抖 */
static uint8_t  s_key_raw_prev = 1U; /* 上一圈的原始电平 */
static uint8_t  s_key_stable   = 1U; /* 消抖后的稳定电平 */
static uint32_t s_key_change_ms;     /* 原始电平最近一次变化的时刻 */

/* ---------------- 内部函数 ---------------- */

/**
 * @brief 进入故障态
 *
 * 顺序很重要：**先停，再改状态**。
 * 如果先改状态再停，中间那一小段时间里机械臂还在按旧指令动，
 * 而状态帧已经报"故障"了，上位机看到的就是"报了故障但还在动"。
 */
static void App_EnterFault(void)
{
    Arm_Hold();                 /* 先停，再改状态，顺序不能反 */
    s_state = SYS_STATE_FAULT;
}

/**
 * @brief 启动回零：四个轴回到零位并切到 RETURN 状态
 *
 * "回零"在这里是开环的：直接命令四个轴输出零位脉宽，靠舵机内部电位器定位，
 * 没有限位开关。上电时也走这条路径（见 App_Init）。
 */
static void App_StartHoming(void)
{
    const int16_t zero[ARM_JOINT_COUNT] = { 0, 0, 0, 0 };

    Arm_SetTarget(zero, 0U, (uint8_t)ARM_PROFILE_SCURVE);
    s_state = SYS_STATE_RETURN;
}

/**
 * @brief 处理 0x21 模式切换命令
 * @param cmd 载荷第 0 字节（0 手动 / 1 自动 / 2 回零 / 3 清除故障）
 *
 * 三条规则：
 *  1. 故障态下只认"清除故障"，其余命令一律忽略；
 *  2. "清除故障"只在故障态下有效，正常状态下发 3 应该是无反应；
 *  3. 回零是流程而不是状态跳转，走 App_StartHoming()。
 */
static void App_HandleMode(uint8_t cmd)
{
    switch (cmd) {
    case MODE_CMD_MANUAL:
        if (s_state != SYS_STATE_FAULT) {
            s_state = SYS_STATE_MANUAL;
        }
        break;

    case MODE_CMD_AUTO:
        if (s_state != SYS_STATE_FAULT) {
            s_state = SYS_STATE_AUTO;
        }
        break;

    case MODE_CMD_RETURN:
        if (s_state != SYS_STATE_FAULT) {
            App_StartHoming();
        }
        break;

    case MODE_CMD_CLEAR_FAULT:
        /* 故障态唯一的出口，且必须是显式命令（任务书 T6） */
        if (s_state == SYS_STATE_FAULT) {
            s_state = SYS_STATE_MANUAL;
        }
        break;

    default:
        break;
    }
}

/**
 * @brief 按帧类型分发一条完整指令
 * @param frame 已通过 CRC 校验的帧
 *
 * 这是协议层与业务层之间的唯一接口：上面是"收到什么字节"，
 * 下面开始就是"机械臂该做什么"。
 *
 * 各类型的处理要点：
 *  0x20 目标：故障/回零途中直接丢弃；否则换算坐标后交给运动层
 *  0x21 模式：交给 App_HandleMode
 *  0x22 急停：载荷为 1 时立即进故障态
 *  0x23 心跳：原样回发序号，并刷新超时计时
 *  0x24 版本：回 0x01 0x00
 *  其它类型：静默忽略（不回包，避免被未知指令牵着走）
 *
 * 注意 resp[] 是复用的：所有回包都组到这个缓冲区里，组完立刻发出去，
 * 不在函数里保存指针，所以不会互相覆盖。
 */
static void App_HandleFrame(const ProtoFrame *frame)
{
    uint8_t resp[PROTO_FRAME_MAX_LEN];

    switch (frame->type) {
    case (uint8_t)PROTO_MSG_TARGET: {
        int16_t q[4];
        uint16_t duration_ms;
        uint8_t profile;

        if (!Proto_DecodeTarget(frame, q, &duration_ms, &profile)) {
            break;                      /* 长度不对，丢帧 */
        }
        if (s_state == SYS_STATE_FAULT) {
            break;                      /* 故障态只认 0x21=3 */
        }
        if (s_state == SYS_STATE_RETURN) {
            break;                      /* 回零途中不接受新目标，避免甩关节 */
        }

        /* 上位机坐标 -> 内部坐标（肩/肘平移 90°），再交给运动层 */
        App_HostToInternal(q);
        Arm_SetTarget(q, duration_ms, profile);
        s_last_target_ms = Sys_Time_Ms();
        s_have_target    = true;
        break;
    }

    case (uint8_t)PROTO_MSG_MODE:
        if (frame->len == PROTO_MODE_PAYLOAD_LEN) {
            App_HandleMode(frame->payload[0]);
        }
        break;

    case (uint8_t)PROTO_MSG_ESTOP:
        /* 急停：立即停输出并进故障态，只有 0x21=3 能复位（任务书 4.4） */
        if ((frame->len == PROTO_ESTOP_PAYLOAD_LEN) && (frame->payload[0] == 1U)) {
            App_EnterFault();
        }
        break;

    case (uint8_t)PROTO_MSG_HEARTBEAT:
        if (frame->len != PROTO_HEARTBEAT_PAYLOAD_LEN) {
            break;
        }
        (void)USB_TRANSPORT->send(resp, Proto_BuildHeartbeat(resp, frame->payload[0]));
        s_last_beat_ms = Sys_Time_Ms();
        s_have_beat    = true;
        break;

    case (uint8_t)PROTO_MSG_VERSION:
        (void)USB_TRANSPORT->send(resp, Proto_BuildVersion(resp));
        break;

    case (uint8_t)PROTO_MSG_PULSE: {
        /* 0x31 调试脉宽（扩展帧）：绕过角度映射，直接把指定脉宽写到 PWM 通道。
         * 故障态下禁止，避免急停之后还能被调试帧推动。 */
        ProtoPulseCmd cmd;

        if (!Proto_DecodePulse(frame, &cmd)) {
            break;
        }
        if (s_state == SYS_STATE_FAULT) {
            break;
        }
        Arm_SetPulseDebug(cmd.servo, cmd.pulse_us);
        (void)USB_TRANSPORT->send(resp, Proto_BuildPulse(resp, &cmd));  /* 原样回显确认 */
        break;
    }

#if (APP_HAS_IMU == 1)
    case (uint8_t)PROTO_MSG_CALIB:
        /* 0x33 零偏校准（扩展帧）：上位机"零偏校准"按钮发载荷 0x01 启动 */
        if ((frame->len != PROTO_CALIB_PAYLOAD_LEN) || (frame->payload[0] != 0x01U)) {
            break;
        }
        /* 运动中的角速度不是零偏，强行校准会把运动量扣进去 -> 回 0x02 失败 */
        if (Arm_IsMoving() || !Mpu6050_IsReady()) {
            (void)USB_TRANSPORT->send(resp, Proto_BuildCalib(resp, 0x02U));
            break;
        }
        Mpu6050_StartCalibration();
        s_calib_pending = true;
        (void)USB_TRANSPORT->send(resp, Proto_BuildCalib(resp, 0x00U)); /* 进行中 */
        break;
#endif

    default:
        break;                          /* 未知类型直接忽略，不回包 */
    }
}

/**
 * @brief 判断指令/心跳是否超时，并在超时的那一刻停住姿态
 * @param now 当前控制节拍（ms）
 *
 * 任务书第 6 节的规定是"保持当前姿态 + 置位 bit5"，**不是**进故障态。
 * 所以这里只调一次 Arm_Hold()（在状态从"正常"翻转成"超时"的那一拍），
 * 后续每拍都只是维持 s_timed_out = true，让上报帧带上 bit5。
 *
 * 为什么要区分"翻转"和"维持"：Arm_Hold() 会停掉插补，如果每拍都调，
 * 上位机恢复发指令后机械臂也动不了——必须允许它在收到新指令后继续。
 *
 * 两个超时都要求"曾经收到过"（s_have_target / s_have_beat）才开始计时，
 * 否则刚上电还没连上位机就会被误判成超时。
 */
static void App_CheckTimeout(uint32_t now)
{
    bool timeout = false;

    if (s_have_target && ((now - s_last_target_ms) > APP_CMD_TIMEOUT_MS)) {
        timeout = true;
    }
    if (s_have_beat && ((now - s_last_beat_ms) > APP_HEARTBEAT_TIMEOUT_MS)) {
        timeout = true;
    }

    if (timeout && !s_timed_out) {
        Arm_Hold();         /* 保持当前姿态，但不禁用后续指令 */
    }
    s_timed_out = timeout;
}

/**
 * @brief 组并发送一帧 0x10 状态上报
 *
 * 流程：取实际角/目标角 → 换算成上位机坐标 → 组装状态位 → 组帧 → 交给传输层。
 *
 * 状态位是"按当前状态逐位或上去"的写法，每一位对应一个明确的来源：
 *  bit0 自动  ← s_state
 *  bit1 回零  ← s_state
 *  bit2 故障  ← s_state
 *  bit3 运动  ← Arm_IsMoving()（插补还没结束）
 *  bit4 IMU   ← s_imu_fault（T4 接入后才有意义）
 *  bit5 超时  ← s_timed_out
 *
 * 发送失败（传输层忙）直接忽略：状态帧是周期性的，下一帧 20ms 后就来，
 * 为了补一帧去阻塞主循环不划算。
 */
static void App_ReportStatus(void)
{
    int16_t act[ARM_JOINT_COUNT];
    int16_t tgt[ARM_JOINT_COUNT];
    int16_t host_act[ARM_JOINT_COUNT];
    int16_t host_tgt[ARM_JOINT_COUNT];
    uint8_t status = 0U;
    uint8_t buf[PROTO_FRAME_MAX_LEN];

    Arm_GetActPos(act);
    Arm_GetTgtPos(tgt);

    /* 内部坐标 -> 上位机坐标，必须和 App_HostToInternal 严格对称 */
    for (uint8_t i = 0U; i < (uint8_t)ARM_JOINT_COUNT; i++) {
        host_act[i] = App_InternalToHost(i, act[i]);
        host_tgt[i] = App_InternalToHost(i, tgt[i]);
    }

    if (s_state == SYS_STATE_AUTO) {
        status |= ST_AUTO;
    }
    if (s_state == SYS_STATE_RETURN) {
        status |= ST_HOMING;
    }
    if (s_state == SYS_STATE_FAULT) {
        status |= ST_FAULT;
    }
    if (Arm_IsMoving()) {
        status |= ST_MOVING;
    }
    if (s_imu_fault) {
        status |= ST_IMU_FAULT;
    }
    if (s_timed_out) {
        status |= ST_CMD_TIMEOUT;
    }

    (void)USB_TRANSPORT->send(buf,
        Proto_BuildStatus(buf, host_act, host_tgt, s_pitch_01deg, status));
}

/**
 * @brief 按键按下（下降沿）时的动作：翻转 LED 状态（任务书 T0）
 *
 * 为什么不再用按键切模式：手动/自动是上位机 0x21 指令的职责，本地按键
 * 和上位机指令两个来源同时改状态机会互相打架（上位机界面显示的和实际不一致）。
 * 任务书 T0 要求的是"按键能翻转 LED 状态"，所以按键只做 LED。
 */
static void App_OnKeyPressed(void)
{
    s_led_enabled = !s_led_enabled;

    if (!s_led_enabled) {
        s_led_on = false;
        HAL_GPIO_WritePin(CHECK_GPIO_Port, CHECK_Pin, GPIO_PIN_RESET);
    }
}

/**
 * @brief 按键扫描与消抖（每圈调用，非阻塞）
 *
 * 用的是"记录原始电平变化的时刻，稳定超过 APP_KEY_DEBOUNCE_MS 才认"的算法：
 *   - 电平一变就记下时刻并返回（不立刻认，等它稳定）；
 *   - 如果这一圈和上一圈一样，且距上次变化已超过消抖时间，才更新稳定值；
 *   - 只在稳定值变成 0（上拉输入，按下为低）时触发一次动作。
 *
 * 这样无论按键抖动多少次，一次按下只会产生一次动作。
 */
static void App_PollKey(void)
{
    const uint8_t raw = (HAL_GPIO_ReadPin(USERKEY_GPIO_Port, USERKEY_Pin) == GPIO_PIN_SET)
                        ? 1U : 0U;
    const uint32_t now = Sys_Time_Ms();

    if (raw != s_key_raw_prev) {
        s_key_raw_prev  = raw;
        s_key_change_ms = now;
        return;
    }
    if (((now - s_key_change_ms) >= APP_KEY_DEBOUNCE_MS) && (raw != s_key_stable)) {
        s_key_stable = raw;
        if (s_key_stable == 0U) {       /* 上拉输入，按下为低电平 -> 下降沿 */
            App_OnKeyPressed();
        }
    }
}

/**
 * @brief LED 闪烁：正常 1Hz，故障 5Hz
 * @param now 当前控制节拍（ms）
 *
 * 用闪烁频率而不是常亮/常灭来表示状态，是因为板子上只有一个用户 LED，
 * 但"正常"和"出事了"必须远远看一眼就能分辨。
 */
static void App_UpdateLed(uint32_t now)
{
    const uint32_t period = (s_state == SYS_STATE_FAULT) ? APP_LED_FAULT_BLINK_MS
                                                         : APP_LED_BLINK_MS;

    if (!s_led_enabled) {
        return;                 /* 按键把 LED 关掉了（T0），保持熄灭 */
    }

    if ((now - s_last_blink_ms) >= period) {
        s_last_blink_ms = now;
        s_led_on = !s_led_on;
        HAL_GPIO_WritePin(CHECK_GPIO_Port, CHECK_Pin,
                          s_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

#if (APP_HAS_IMU == 1)
/**
 * @brief 组并发送 0x30 传感器原始数据帧（调试页用）
 *
 * 0x10 状态帧里只有一个 pitch，标定时看不到三轴原始值，
 * 无法判断"轴向对不对、零偏多大"。这个扩展帧把 8 个数一次报上去：
 *   ax ay az（mg） / gx gy gz（0.1°/s） / 温度（0.1°C） / pitch（0.1°）
 *
 * 单位换算是简单的整数运算：
 *   加速度 16384 LSB/g  -> *1000/16384 得到 mg
 *   陀螺    131 LSB/(°/s) -> *10/131  得到 0.1°/s
 *   温度    raw/340+36.53 -> *10/340+365 得到 0.1°C
 */
static void App_ReportSensor(void)
{
    Mpu6050Raw raw;
    int16_t v[8];
    uint8_t buf[PROTO_FRAME_MAX_LEN];

    if (!Mpu6050_GetLastRaw(&raw)) {
        return;
    }

    v[0] = (int16_t)(((int32_t)raw.ax * 1000) / 16384);
    v[1] = (int16_t)(((int32_t)raw.ay * 1000) / 16384);
    v[2] = (int16_t)(((int32_t)raw.az * 1000) / 16384);

    /* 角速度减掉静止零偏后再上报：这样上位机的读数曲线就代表"真实转动"，
     * 零偏校准的效果能直接看出来（未校准时 bias 为 0，不影响功能）。 */
    {
        float bias[3];
        Mpu6050_GetGyroBias(bias);
        v[3] = (int16_t)(((float)raw.gx - bias[0]) * 10.0f / MPU6050_GYRO_LSB_PER_DPS);
        v[4] = (int16_t)(((float)raw.gy - bias[1]) * 10.0f / MPU6050_GYRO_LSB_PER_DPS);
        v[5] = (int16_t)(((float)raw.gz - bias[2]) * 10.0f / MPU6050_GYRO_LSB_PER_DPS);
    }

    v[6] = (int16_t)((((int32_t)raw.temp * 10) / 340) + 365);
    v[7] = Mpu6050_GetPitch01deg();

    (void)USB_TRANSPORT->send(buf, Proto_BuildSensor(buf, v));
}

/**
 * @brief 50Hz 传感器任务：读一次 MPU6050，把健康状态与俯仰角交给故障保护
 *
 * 为什么放 50Hz 而不是 200Hz：
 *   一次 14 字节 I2C 读约 315µs，插在 200Hz 插补中间会造成不必要的节拍抖动；
 *   而 pitch 每 50Hz 才上报一次，读得再快也没有意义。
 *
 * 读失败不会立刻故障——App_UpdatePitch() 内部从第一次失败开始计时，
 * 连续 1 秒读不到才置 bit4 并进入故障态（任务书 T4 的"1 秒内进入安全态"）。
 *
 * 每 5 个周期（10Hz）额外发一帧 0x30 原始数据，供上位机调试页显示。
 */
static void App_ImuTask(void)
{
    static uint8_t sensor_div;
    uint8_t buf[PROTO_FRAME_MAX_LEN];

    App_UpdatePitch(Mpu6050_Update(), Mpu6050_GetPitch01deg());

    /* 校准结束：把先前回的 0x00（进行中）补发成 0x01（完成），
     * 上位机据此提示"校准完成"。 */
    if (s_calib_pending && !Mpu6050_IsCalibrating()) {
        s_calib_pending = false;
        (void)USB_TRANSPORT->send(buf, Proto_BuildCalib(buf, 0x01U));
    }

    sensor_div++;
    if (sensor_div >= 5U) {
        sensor_div = 0U;
        App_ReportSensor();
    }
}
#endif

#if (APP_HAS_USART == 1)
/**
 * @brief T0 开机自检：打印工程名、系统时钟频率、复位原因（一行）
 *
 * 只在 App_Init() 里调用一次。115200 下这一行约 7ms，放进主循环会吃掉
 * 1.4 个控制周期，所以"开机打一行"是唯一正确的用法。
 *
 * 复位标志读完必须清掉（__HAL_RCC_CLEAR_RESET_FLAGS），
 * 否则下次开机还会报出上一次的原因——这是新手最容易踩的坑。
 */
static void App_SelfTest(void)
{
    const char *cause = "UNKNOWN";

    if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST)) {
        cause = "POR";      /* 上电复位 */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
        cause = "PIN";      /* 复位引脚被拉低（按了复位键） */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) {
        cause = "BOR";      /* 欠压复位 */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
        cause = "SFT";      /* 软件复位（含调试器复位） */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        cause = "IWDG";     /* 独立看门狗 */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
        cause = "WWDG";     /* 窗口看门狗 */
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) {
        cause = "LPWR";     /* 低功耗唤醒 */
    }

    Bsp_Uart_Printf("[BOOT] project=%s sysclk=%luHz reset=%s\r\n",
                    APP_PROJECT_NAME,
                    (unsigned long)HAL_RCC_GetSysClockFreq(),
                    cause);

    __HAL_RCC_CLEAR_RESET_FLAGS();
}
#endif

/* ==================== 对外接口 ==================== */

/**
 * @brief 应用层初始化
 *
 * 顺序有讲究：
 *  1. 先初始化传输层（环形缓冲必须先就绪，否则 USB 中断一进来就可能踩空）；
 *  2. 复位协议解析器；
 *  3. 初始化运动层（启动四路 PWM、输出零位）；
 *  4. 把状态和时间戳摆到初值；
 *  5. 最后启动回零流程。
 *
 * 时间戳全部取同一个 now，避免上电瞬间几个"上次执行时刻"不一致导致
 * 第一圈就连着触发好几个周期任务。
 */
void App_Init(void)
{
#if (APP_HAS_USART == 1)
    /* T0：开机自检打印。放在最前面，让上位机/串口助手立刻看到启动信息。
     * 只打一次（约 7ms），之后主循环不再有任何串口输出。 */
    Bsp_Uart_Init(&huart2);
    App_SelfTest();
#endif

    USB_TRANSPORT->init();

#if (APP_HAS_USART == 1)
    /* USART2 作为第二条协议链路：接收 A2 控制盒发来的帧 */
    Bsp_Uart_StartRx();
#endif

    Proto_Init(&s_ctx_usb);
    Proto_Init(&s_ctx_uart);

    Arm_Init();

#if (APP_HAS_IMU == 1)
    /* 传感器初始化 + 启动零偏校准。
     * 接下来 3 秒（150 个样本）机械臂要保持静止，否则会把运动当成零偏扣掉。 */
    Mpu6050_Init(&hi2c2);
    Mpu6050_StartCalibration();
#endif

    s_state        = SYS_STATE_RETURN;   /* 上电自动回零（任务书 T3） */
    s_last_ctrl_ms = Sys_Time_Ms();
    s_last_report_ms = s_last_ctrl_ms;
    s_last_blink_ms  = s_last_ctrl_ms;
    s_led_enabled    = true;             /* 上电默认 1 Hz 闪烁（T0） */
    s_last_target_ms = s_last_ctrl_ms;
    s_last_beat_ms   = s_last_ctrl_ms;

    App_StartHoming();
}

/**
 * @brief 主循环任务：一次调用做一轮"收、处理、定时任务"
 *
 * 五个步骤，全部非阻塞：
 *  1. 收：把传输层环形缓冲里的字节全部喂进协议解析器；
 *  2. 处理：把解析出的完整帧逐条分发；
 *  3. 200Hz：插补一步 + 超时判断 + 回零收尾；
 *  4. 50Hz：上报状态帧；
 *  5. 每圈：按键扫描 + LED。
 *
 * 注意第 1 步和第 2 步都是 while 循环：一次把积压的数据处理完，
 * 但循环体里没有任何等待，所以最坏情况下也只是多转几圈，不会卡住节拍。
 */
void App_Loop(void)
{
    uint8_t byte;
    ProtoFrame frame;
    uint32_t now;

    /* 1. 收：两条链路各自喂进自己的解析器（非阻塞，能收多少收多少） */
    while (USB_TRANSPORT->rx_pop(&byte)) {
        Proto_FeedByte(&s_ctx_usb, byte);
    }
#if (APP_HAS_USART == 1)
    while (Bsp_Uart_RxPop(&byte)) {
        Proto_FeedByte(&s_ctx_uart, byte);
    }
#endif

    /* 2. 处理：两条链路解析出的完整帧都交给同一个分发函数 */
    while (Proto_PopFrame(&s_ctx_usb, &frame)) {
        App_HandleFrame(&frame);
    }
#if (APP_HAS_USART == 1)
    while (Proto_PopFrame(&s_ctx_uart, &frame)) {
        App_HandleFrame(&frame);
    }
#endif

    now = Sys_Time_Ms();

    /* 3. 200Hz：插补 + 超时判断 + 回零收尾 */
    if ((now - s_last_ctrl_ms) >= APP_CTRL_PERIOD_MS) {
        s_last_ctrl_ms = now;
        Arm_Update();
        App_CheckTimeout(now);

        if ((s_state == SYS_STATE_RETURN) && !Arm_IsMoving()) {
            s_state = SYS_STATE_MANUAL;     /* 回零完成 */
        }
    }

    /* 4. 50Hz：读传感器 + 状态上报 */
    if ((now - s_last_report_ms) >= APP_REPORT_PERIOD_MS) {
        s_last_report_ms = now;

#if (APP_HAS_IMU == 1)
        App_ImuTask();
#endif

        App_ReportStatus();
    }

    /* 5. 按键 + LED */
    App_PollKey();
    App_UpdateLed(now);
}

/**
 * @brief 把传感器的俯仰角与健康状态交给应用层（T4）
 * @param healthy     本次读取是否成功
 * @param pitch_01deg 读到的俯仰角（0.1°）
 *
 * 逻辑分两支：
 *  成功：刷新俯仰角、清掉故障标志、重置失败计时；
 *  失败：从第一次失败开始计时，连续失败超过 APP_IMU_TIMEOUT_MS（1 秒）
 *        就置 bit4 并进入故障态（任务书 T4 要求 1 秒内停输出）。
 *
 * 由 App_ImuTask() 在 50Hz 任务里调用。读失败不会立刻故障，
 * 要连续 1 秒读不到才触发，避免偶发一次 NAK 就让机械臂停机。
 */
void App_UpdatePitch(bool healthy, int16_t pitch_01deg)
{
    static uint32_t fail_since_ms;

    s_pitch_01deg = healthy ? pitch_01deg : s_pitch_01deg;

    if (healthy) {
        fail_since_ms = Sys_Time_Ms();
        if (s_imu_fault) {
            s_imu_fault = false;
        }
        return;
    }

    if ((!s_imu_fault) && ((Sys_Time_Ms() - fail_since_ms) >= APP_IMU_TIMEOUT_MS)) {
        s_imu_fault = true;
        App_EnterFault();   /* 1 秒内停止输出 + bit4/bit2（任务书 T4） */
    }
}
