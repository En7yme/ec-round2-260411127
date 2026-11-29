/**
 * @file  app_task.c
 * @brief 四态状态机 + 周期调度 + 协议命令分发（任务书 T6 / T2 / T3 / 第 6 节超时表）
 *
 * 状态迁移：
 *
 *       上电
 *        |
 *        v
 *   +---------+  回零完成   +----------+  0x21=0/1 或按键  +--------+
 *   | RETURN  |------------>| MANUAL   |<------------------>| AUTO   |
 *   +---------+             +----------+                    +--------+
 *        |                       |                              |
 *        | 0x21=2                | 0x22=1 / I2C 故障            | 0x22=1 / I2C 故障
 *        +-----------------------+--------------+---------------+
 *                                              v
 *                                        +-----------+
 *                                        |  FAULT    |  只能 0x21=3 复位
 *                                        +-----------+
 *
 * 注意：0x21 的载荷 3 是“清除故障”命令，不是第四个状态。
 * “3 秒没收到指令/心跳”只置 bit5 并保持姿态，不进 FAULT（任务书第 6 节）。
 */
#include "app_task.h"

#include "arm.h"
#include "bsp_time.h"
#include "bsp_usb.h"
#include "main.h"
#include "protocol.h"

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

static bool App_JointUsesHostOffset(uint8_t joint)
{
    return (joint == (uint8_t)ARM_JOINT_SHOULDER) || (joint == (uint8_t)ARM_JOINT_ELBOW);
}

/* 上位机坐标 -> 内部坐标 */
static void App_HostToInternal(int16_t q[ARM_JOINT_COUNT])
{
    for (uint8_t i = 0U; i < (uint8_t)ARM_JOINT_COUNT; i++) {
        if (App_JointUsesHostOffset(i)) {
            q[i] = (int16_t)(q[i] - HOST_ANGLE_OFFSET_01DEG);
        }
    }
}

/* 内部坐标 -> 上位机坐标（必须和上面严格对称，否则上位机会越画越偏） */
static int16_t App_InternalToHost(uint8_t joint, int16_t angle_01deg)
{
    if (App_JointUsesHostOffset(joint)) {
        return (int16_t)(angle_01deg + HOST_ANGLE_OFFSET_01DEG);
    }
    return angle_01deg;
}

/* ---------------- 状态与命令 ---------------- */
typedef enum {
    SYS_STATE_MANUAL = 0,
    SYS_STATE_AUTO   = 1,
    SYS_STATE_RETURN = 2,
    SYS_STATE_FAULT  = 3
} SysState;

/* 0x21 载荷取值（任务书 4.3） */
typedef enum {
    MODE_CMD_MANUAL      = 0,
    MODE_CMD_AUTO        = 1,
    MODE_CMD_RETURN      = 2,
    MODE_CMD_CLEAR_FAULT = 3
} ModeCmd;

/* 状态位定义（任务书附件一 4.1） */
#define ST_AUTO          0x01U   /* bit0 1=自动 */
#define ST_HOMING        0x02U   /* bit1 1=正在回零 */
#define ST_FAULT         0x04U   /* bit2 1=故障态 */
#define ST_MOVING        0x08U   /* bit3 1=正在运动 */
#define ST_IMU_FAULT     0x10U   /* bit4 1=I2C 传感器失效 */
#define ST_CMD_TIMEOUT   0x20U   /* bit5 1=指令/心跳超时 */

/* ---------------- 运行状态 ---------------- */
static SysState s_state;
static uint32_t s_last_ctrl_ms;
static uint32_t s_last_report_ms;
static uint32_t s_last_blink_ms;
static bool     s_led_on;

static uint32_t s_last_target_ms;
static uint32_t s_last_beat_ms;
static bool     s_have_target;      /* 收到过 0x20 才开始判指令超时 */
static bool     s_have_beat;        /* 收到过 0x23 才开始判心跳超时 */
static bool     s_timed_out;        /* 当前是否处于超时保持状态 */
static bool     s_imu_fault;
static int16_t  s_pitch_01deg;

static uint8_t  s_key_raw_prev = 1U;
static uint8_t  s_key_stable   = 1U;
static uint32_t s_key_change_ms;

/* ---------------- 内部函数 ---------------- */

static void App_EnterFault(void)
{
    Arm_Hold();                 /* 先停，再改状态，顺序不能反 */
    s_state = SYS_STATE_FAULT;
}

static void App_StartHoming(void)
{
    const int16_t zero[ARM_JOINT_COUNT] = { 0, 0, 0, 0 };

    Arm_SetTarget(zero, 0U, (uint8_t)ARM_PROFILE_SCURVE);
    s_state = SYS_STATE_RETURN;
}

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

    default:
        break;                          /* 未知类型直接忽略，不回包 */
    }
}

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

static void App_OnKeyPressed(void)
{
    if (s_state == SYS_STATE_FAULT) {
        return;             /* 故障态只能由 0x21=3 复位，按键不行 */
    }
    if (s_state == SYS_STATE_RETURN) {
        return;             /* 回零途中不打断 */
    }
    s_state = (s_state == SYS_STATE_MANUAL) ? SYS_STATE_AUTO : SYS_STATE_MANUAL;
}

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

static void App_UpdateLed(uint32_t now)
{
    const uint32_t period = (s_state == SYS_STATE_FAULT) ? APP_LED_FAULT_BLINK_MS
                                                         : APP_LED_BLINK_MS;

    if ((now - s_last_blink_ms) >= period) {
        s_last_blink_ms = now;
        s_led_on = !s_led_on;
        HAL_GPIO_WritePin(CHECK_GPIO_Port, CHECK_Pin,
                          s_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/* ==================== 对外接口 ==================== */

void App_Init(void)
{
    USB_TRANSPORT->init();
    Proto_Reset();
    Arm_Init();

    s_state        = SYS_STATE_RETURN;   /* 上电自动回零（任务书 T3） */
    s_last_ctrl_ms = Sys_Time_Ms();
    s_last_report_ms = s_last_ctrl_ms;
    s_last_blink_ms  = s_last_ctrl_ms;
    s_last_target_ms = s_last_ctrl_ms;
    s_last_beat_ms   = s_last_ctrl_ms;

    App_StartHoming();
}

void App_Loop(void)
{
    uint8_t byte;
    ProtoFrame frame;
    uint32_t now;

    /* 1. 收：把传输层收到的字节喂给解析器（非阻塞，能收多少收多少） */
    while (USB_TRANSPORT->rx_pop(&byte)) {
        Proto_FeedByte(byte);
    }

    /* 2. 处理：已经把完整帧排好队了，逐帧分发 */
    while (Proto_PopFrame(&frame)) {
        App_HandleFrame(&frame);
    }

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

    /* 4. 50Hz：状态上报 */
    if ((now - s_last_report_ms) >= APP_REPORT_PERIOD_MS) {
        s_last_report_ms = now;
        App_ReportStatus();
    }

    /* 5. 按键 + LED */
    App_PollKey();
    App_UpdateLed(now);
}

/**
 * @brief 给 T4（MPU6050）预留的接口：读到俯仰角就塞进来，读失败就报 false
 * @note  现在还没有 I2C，所以没人调用它，pitch 一直是 0（任务书允许无传感器时填 0）。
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

    if ((Sys_Time_Ms() - fail_since_ms) >= APP_IMU_TIMEOUT_MS) {
        s_imu_fault = true;
        App_EnterFault();   /* 1 秒内停止输出 + bit4/bit2（任务书 T4） */
    }
}
