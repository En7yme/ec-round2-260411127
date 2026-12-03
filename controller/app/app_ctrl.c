/**
 * @file    app_ctrl.c
 * @brief   控制盒应用层：摇杆 → 目标角度 → 组帧发送（A2）
 *
 * ==========================================================================
 * 映射关系（答辩要讲清楚的就是这一段）
 * ==========================================================================
 *   摇杆归一化值 u ∈ [−1.0, +1.0]
 *        │  × 该轴满速 VMAX        ← 决定"推到底有多快"
 *        ▼
 *   目标速度 v_target（0.1°/s）
 *        │  按加速度 ACC 做斜坡     ← 防止推杆瞬间机械臂猛冲
 *        ▼
 *   当前速度 v（0.1°/s）
 *        │  × Δt 积分
 *        ▼
 *   目标角度 q（0.1°） ──► 软限位钳位 ──► 20 Hz 发 0x20
 *
 * 为什么是速度映射不是绝对映射：
 *   摇杆的物理行程只有几十度，绝对映射的精度全靠 ADC 分压，抖动会有好几度；
 *   速度映射只关心"推多少 = 多快"，回中即停，手感更像遥控器。
 *
 * ==========================================================================
 * 坐标约定
 * ==========================================================================
 *   控制盒直接发**上位机坐标**（底座 −180°~+180°、肩/肘 0°~180°、夹爪 0°~90°），
 *   与上位机、机械臂三方的约定完全一致，中间的 0~180 ↔ −90~+90 平移由机械臂自己做。
 */
#include "app_ctrl.h"

#include "ctrl_config.h"
#include "joystick.h"
#include "link.h"

#include "adc.h"
#include "main.h"
#include "usart.h"

#include <stddef.h>

/* ADC1 的 DMA 目标缓冲区：4 个通道循环写入 */
static volatile uint16_t s_adc_buf[CTRL_JOY_NUM];

/* ---------------- 四轴配置 ---------------- */
typedef struct {
    uint8_t  axis;      /* 对应哪个摇杆轴 */
    int16_t  pos_min;   /* 软限位，0.1° */
    int16_t  pos_max;
    int16_t  pos_init;  /* 上电初始目标 */
    float    v_max;     /* 满偏速度，0.1°/s */
    float    acc;       /* 加速度限幅，0.1°/s² */
} JointCfg;

static const JointCfg k_joint[4] = {
    /* 左摇杆 X → 底座 */
    [0] = { 0U, CTRL_Q1_MIN, CTRL_Q1_MAX, CTRL_Q1_INIT, CTRL_Q1_VMAX, CTRL_Q1_ACC },
    /* 左摇杆 Y → 肩 */
    [1] = { 1U, CTRL_Q2_MIN, CTRL_Q2_MAX, CTRL_Q2_INIT, CTRL_Q2_VMAX, CTRL_Q2_ACC },
    /* 右摇杆 X → 肘 */
    [2] = { 2U, CTRL_Q3_MIN, CTRL_Q3_MAX, CTRL_Q3_INIT, CTRL_Q3_VMAX, CTRL_Q3_ACC },
    /* 右摇杆 Y → 夹爪 */
    [3] = { 3U, CTRL_Q4_MIN, CTRL_Q4_MAX, CTRL_Q4_INIT, CTRL_Q4_VMAX, CTRL_Q4_ACC },
};

/* 位置用浮点累加：0.1° 的整数分辨率下，慢速时每拍增量不到 0.1°，整数会卡住 */
static float s_pos[4];
static float s_speed[4];

/* ---------------- 按键 ---------------- */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    bool          raw_prev;     /* 上一圈的原始电平（true = 按下） */
    bool          stable;       /* 消抖后的电平 */
    uint32_t      change_ms;    /* 原始电平最近一次变化的时刻 */
    uint32_t      press_ms;     /* 按下的时刻 */
    bool          long_fired;   /* 本次按住是否已经触发过长按动作 */
} Key;

/* PA4 = 左摇杆按键，PA5 = 右摇杆按键（CubeMX 配成上拉输入，按下为低） */
static Key s_key_roll = { GPIOA, GPIO_PIN_4, false, false, 0U, 0U, false };  /* 回零 / 清故障 */
static Key s_key_mode = { GPIOA, GPIO_PIN_5, false, false, 0U, 0U, false };  /* 模式 / 急停 */

/* ---------------- 周期计时 ---------------- */
static uint32_t s_last_ctrl_ms;
static uint32_t s_last_send_ms;
static uint32_t s_last_beat_ms;

/* 本地记录的"当前是否自动模式"，用于短按切换 */
static bool s_auto_mode;

/**
 * @brief 单轴：摇杆 → 目标速度 → 加速度斜坡 → 位置积分 → 限位钳位
 * @param j   轴号
 * @param dt_s 控制周期，秒
 */
static void Ctrl_UpdateJoint(uint8_t j, float dt_s)
{
    const JointCfg *cfg = &k_joint[j];
    float v_target = Joy_GetAxis(cfg->axis) * cfg->v_max;
    float step_acc = cfg->acc * dt_s;

    /* 1. 速度斜坡：不允许速度突变，推杆再猛也是"加速"过去 */
    if (s_speed[j] < v_target) {
        s_speed[j] += step_acc;
        if (s_speed[j] > v_target) {
            s_speed[j] = v_target;
        }
    } else if (s_speed[j] > v_target) {
        s_speed[j] -= step_acc;
        if (s_speed[j] < v_target) {
            s_speed[j] = v_target;
        }
    }

    /* 2. 位置积分 */
    s_pos[j] += s_speed[j] * dt_s;

    /* 3. 软限位：撞到就停，并强制速度归零，避免"顶着限位还在积分" */
    if (s_pos[j] > (float)cfg->pos_max) {
        s_pos[j]   = (float)cfg->pos_max;
        s_speed[j] = 0.0f;
    } else if (s_pos[j] < (float)cfg->pos_min) {
        s_pos[j]   = (float)cfg->pos_min;
        s_speed[j] = 0.0f;
    }
}

/**
 * @brief 按键扫描：消抖 + 短按/长按判定
 * @param k       按键实例
 * @param now     当前毫秒
 * @param on_short 短按（抬起且未触发长按）时调用
 * @param on_long  按住超过 CTRL_LONG_PRESS_MS 时调用一次
 */
static void Ctrl_PollKey(Key *k, uint32_t now,
                         void (*on_short)(void), void (*on_long)(void))
{
    bool raw = (HAL_GPIO_ReadPin(k->port, k->pin) == GPIO_PIN_RESET);

    if (raw != k->raw_prev) {
        k->raw_prev  = raw;
        k->change_ms = now;
        return;                         /* 电平变了，等它稳定 */
    }

    if ((now - k->change_ms) < CTRL_KEY_DEBOUNCE_MS) {
        return;                         /* 还没消抖完 */
    }

    if (raw != k->stable) {
        k->stable = raw;
        if (k->stable) {
            k->press_ms   = now;        /* 按下沿 */
            k->long_fired = false;
        } else {
            if (!k->long_fired) {
                on_short();             /* 抬起沿，且没触发过长按 → 短按 */
            }
        }
        return;
    }

    /* 按住不放：到时间就触发一次长按动作 */
    if (k->stable && (!k->long_fired) && ((now - k->press_ms) >= CTRL_LONG_PRESS_MS)) {
        k->long_fired = true;
        on_long();
    }
}

/* ---------------- 四个按键动作 ---------------- */
static void Key_Roll_Short(void)
{
    (void)Link_SendMode(2U);            /* 0x21=2 回零 */
}

static void Key_Roll_Long(void)
{
    (void)Link_SendMode(3U);            /* 0x21=3 清除故障 */
}

static void Key_Mode_Short(void)
{
    s_auto_mode = !s_auto_mode;
    (void)Link_SendMode(s_auto_mode ? 1U : 0U);
}

static void Key_Mode_Long(void)
{
    (void)Link_SendEstop();             /* 0x22=1 急停 */
}

void App_Init(void)
{
    for (uint8_t j = 0U; j < 4U; j++) {
        s_pos[j]   = (float)k_joint[j].pos_init;
        s_speed[j] = 0.0f;
    }
    s_auto_mode = false;

    Link_Init(&huart1);

    /* 启动 ADC 的 DMA 循环搬运：之后 s_adc_buf 由硬件自动刷新 */
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, CTRL_JOY_NUM);

    Joy_Init(s_adc_buf);

    /* 标定各轴中位：上电瞬间摇杆必须处于自由回中状态，约 16 ms */
    Joy_CalibrateCenter();

    s_last_ctrl_ms = HAL_GetTick();
    s_last_send_ms = s_last_ctrl_ms;
    s_last_beat_ms = s_last_ctrl_ms;
}

void App_Loop(void)
{
    const uint32_t now = HAL_GetTick();

    /* 1. 200 Hz：采样 + 规划 + 积分 */
    if ((now - s_last_ctrl_ms) >= CTRL_CTRL_PERIOD_MS) {
        s_last_ctrl_ms += CTRL_CTRL_PERIOD_MS;

        Joy_Update();

        const float dt_s = (float)CTRL_CTRL_PERIOD_MS / 1000.0f;
        for (uint8_t j = 0U; j < 4U; j++) {
            Ctrl_UpdateJoint(j, dt_s);
        }
    }

    /* 2. 20 Hz：把当前目标角发给机械臂（回中也照发，保持链路活跃） */
    if ((now - s_last_send_ms) >= CTRL_SEND_PERIOD_MS) {
        int16_t q[4];

        s_last_send_ms += CTRL_SEND_PERIOD_MS;

        for (uint8_t j = 0U; j < 4U; j++) {
            q[j] = (int16_t)((s_pos[j] >= 0.0f) ? (s_pos[j] + 0.5f) : (s_pos[j] - 0.5f));
        }
        (void)Link_SendTarget(q, CTRL_TARGET_DURATION_MS, CTRL_PROFILE);
    }

    /* 3. 1 Hz：心跳，避免机械臂误判"心跳超时" */
    if ((now - s_last_beat_ms) >= CTRL_BEAT_PERIOD_MS) {
        s_last_beat_ms += CTRL_BEAT_PERIOD_MS;
        (void)Link_SendHeartbeat();
    }

    /* 4. 按键 */
    Ctrl_PollKey(&s_key_roll, now, Key_Roll_Short, Key_Roll_Long);
    Ctrl_PollKey(&s_key_mode, now, Key_Mode_Short, Key_Mode_Long);
}
