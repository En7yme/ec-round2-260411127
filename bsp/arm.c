/**
 * @file    arm.c
 * @brief   四自由度舵机机械臂：角度<->脉宽、软限位、多轴同步插补
 *
 * ==========================================================================
 * 一、这个文件只做三件事
 * ==========================================================================
 *   1) 角度换成脉宽 —— 查一张标定表，代码里不写死 500 / 2500；
 *   2) 时间换成进度 —— p = 已过时间 / 总时间，再用曲线 f(p) 变形；
 *   3) 进度写进寄存器 —— 位置舵机用 f 算脉宽，连续旋转底座用 f 的导数算速度。
 *
 * 数据流（从收到目标到出波形）：
 *
 *   Arm_SetTarget(目标角度, 时长, 曲线)
 *        │ ① 软限位钳位（越界就截断，绝不输出超行程脉宽）
 *        │ ② 角度 -> 起点脉宽 / 目标脉宽（查标定表）
 *        │ ③ 估时长（duration=0 时，按标定最大速度算最短时间）
 *        │ ④ 记住 t0、duration、曲线类型
 *        ▼
 *   Arm_Update()   ← 上层每 5ms 调一次（200Hz）
 *        │ ① p = (now - t0) / duration，到时间了就是 1
 *        │ ② f = 位置曲线(p)      -> 位置舵机用
 *        │ ③ v = 速度曲线(p)      -> 连续旋转底座用
 *        │ ④ 脉宽 = 起点 + (目标-起点) × f   -> 写 TIM4->CCR
 *        ▼
 *   TIM4 四路 50Hz PWM（周期 20000us，1us 分辨率）
 *
 * ==========================================================================
 * 二、硬件事实：四路里有一路不是"位置舵机"
 * ==========================================================================
 *   0 号 底座   PB6 / TIM4_CH1   360° 连续旋转舵机（只认速度，1500us=停）
 *   1 号 肩     PB7 / TIM4_CH2   180° 位置舵机（500~2500us 对应 -90°~+90°）
 *   2 号 肘     PB8 / TIM4_CH3   180° 位置舵机
 *   3 号 夹爪   PB9 / TIM4_CH4   180° 位置舵机（连杆结构，1200~1350us）
 *
 * 底座和另外三个不是"精度高低"的差别，是"有没有位置反馈"的差别：
 * 连续旋转舵机内部没有电位器，代码只能靠"速度 × 时间"积分出角度，也就是开环。
 * 所以底座这一路的写法（速度曲线 + 积分）和另外三路（位置曲线 + 插值）不同，
 * 这不是代码写歪了，是硬件决定的。
 *
 * 注意：任务书 T1 的"同一角度重复定位误差 ≤1°"、T3 的"断电重启零位复现 ≤1°"，
 * 对开环的连续旋转舵机在物理上做不到。答辩时要主动说明这个取舍，
 * 而不是等评委问出来——主动说明是"我知道边界在哪"，被问出来才是"没想清楚"。
 *
 * ==========================================================================
 * 三、单位约定（看到后缀就知道是什么，别再靠猜）
 * ==========================================================================
 *   _01deg    角度，单位 0.1°。900 就是 90.0°，和协议一致
 *   _us       脉宽，单位微秒。1500us 是舵机中位
 *   _ms       时间，单位毫秒
 *   _dps      角速度，单位 °/s（degree per second）
 *   _01deg_s  角速度，单位 0.1°/s
 *
 * 单位混用是嵌入式最贵的 bug：原来那份代码里"拿角度和脉宽比大小"就是这么来的，
 * 结果夹爪永远不动。所以这里所有变量名都带单位后缀。
 *
 * ==========================================================================
 * 四、建议阅读顺序（别从第一行顺着读）
 * ==========================================================================
 *   1. Arm_Update()        —— 只看 p、f、写 CCR 这三件事
 *   2. Arm_SetTarget()     —— 看钳位、换算、估时间
 *   3. Profile_Position()  —— 只看最后那个 3p²-2p³
 *   4. Base_ApplyOffset()  —— 底座为什么是"给速度"不是"给角度"
 *   梯形曲线那段看不懂可以先跳过，它和 S 曲线只是形状不同，用法完全一样。
 */
#include "arm.h"

#include "bsp_time.h"
#include "main.h"
#include "tim.h"

#include <math.h>

/* ==========================================================================
 * 五、位置舵机标定表（只覆盖 1~3 号）
 * ==========================================================================
 * 换舵机、改机械结构、改装配零位，只改这张表，下面几行插补代码一个字都不用动。
 *
 * 每一列怎么来的：
 *   tim_channel     CubeMX 里 TIM4 的通道，和 PB7~PB9 一一对应，别改
 *   ang_min/max     机械允许的软限位（不是舵机极限）。留 5~10° 余量，
 *                   撞限位会堵转，堵转 2 秒 SG90 就扫齿
 *   pulse_min/max   上面两个角度实测出来的脉宽。用示波器，或者"慢慢加脉宽直到
 *                   舵机刚好到机械端点"的办法量，别照抄手册
 *   max_speed       空载角速度，只用于 duration=0 时估时间。手册写 0.1s/60°
 *                   就是 6000，但带载会慢，实测再填
 *
 * 这里用了 C 的"指定初始化器"（designated initializer）：
 *   直接写 [ARM_JOINT_SHOULDER] = {...}，下标用枚举名而不是 0/1/2，
 *   以后即使关节顺序变了也不会错位。0 号底座没有条目，所以是默认的全 0，
 *   它走下面的 BASE_* 一组宏，不查这张表。
 *
 * 提示：夹爪是连杆结构，"舵机角度"和"爪子开合角度"不是线性关系，
 * 这里用 1200~1350us 做线性近似，够用但不精确。要更准就做一张查表。
 */
typedef struct {
    uint32_t tim_channel;       /* TIM4 通道 */
    int8_t   dir;               /* +1 正向 / -1 镜像（舵机装反了就用它，不要改接线） */
    int16_t  ang_min_01deg;     /* 软限位下限，0.1° */
    int16_t  ang_max_01deg;     /* 软限位上限，0.1° */
    uint16_t pulse_min_us;      /* dir=+1 时对应 ang_min；dir=-1 时对应 ang_max */
    uint16_t pulse_max_us;      /* 同上，方向随 dir 翻转 */
    uint16_t max_speed_01deg_s; /* 空载最大角速度，0.1°/s */
} ArmJointCfg;

static const ArmJointCfg k_joint_cfg[ARM_JOINT_COUNT] = {
    /* 肩：-90.0° ~ +90.0° -> 561us ~ 2333us。
     *
     * 为什么不直接用 500~2500：实测这颗 MG90S 在 500~2500us 内的实际行程约 203°，
     * 而机构只要求 0~180°。若照抄 500/2500，上位机发 90° 时机械臂实际在 95.3°，
     * 角度整体放大约 12.9%（实测：host 5.5° 对应机械 0°，host 165° 对应机械 180°）。
     * 收窄到 561~2333 后，指令角与机械角一一对应，T1/T2/T3 的行程与限位才准。
     * 换舵机或改连杆后必须重新实测这两个端点。 */
    [ARM_JOINT_SHOULDER] = { TIM_CHANNEL_2, +1, -900, 900,  561, 2333, 3000U },
    /* 肘：同上，但舵机装反了，所以 dir = -1：内部角度增大时脉宽反而减小。
     * 这就是任务书 T3 要的"方向"参数——硬件装反用软件翻，不要动接线。 */
    [ARM_JOINT_ELBOW]    = { TIM_CHANNEL_3, -1, -900, 900,  561, 2333, 3000U },
    /* 夹爪：0.0° ~ +90.0° -> 1200us ~ 1350us（实测，换连杆必须重标） */
    [ARM_JOINT_GRIPPER]  = { TIM_CHANNEL_4, +1,    0, 900, 1200, 1350,  900U },
};

/* ==========================================================================
 * 六、连续旋转底座的标定
 * ==========================================================================
 * 底座固定是 360° 连续旋转舵机，不查上面的表，参数在这里。
 *
 * 标定方法（五分钟能测完）：
 *   1. 把底座架空，别装手臂；
 *   2. 代码里临时让它转 360°（发 q0=3600，duration 给 2000ms）；
 *   3. 用秒表量实际转一圈用了几秒 T，BASE_MAX_SPEED_DPS = 360 / T；
 *   4. 如果 400us 偏置它转不到满速，或者会抖，把 BASE_PULSE_OFFSET_MAX_US 调小。
 *
 * 这几个数的物理意义：
 *   BASE_TIM_CHANNEL         底座 PWM 通道，PB6
 *   BASE_PULSE_CENTER_US     1500us = 停。连续舵机的"零"不是角度，是"不转"
 *   BASE_PULSE_OFFSET_MAX_US 相对 1500 的最大偏置。给太大，舵机内部会撞限位堵转
 *   BASE_MAX_SPEED_DPS       满偏置时对应的角速度，标定得到
 *   BASE_ANGLE_LIMIT_01DEG   开环估算角度的软限位 ±360°，防止积分越跑越离谱
 */
#define BASE_TIM_CHANNEL           TIM_CHANNEL_1
#define BASE_PULSE_CENTER_US       1500U
#define BASE_PULSE_OFFSET_MAX_US   400.0f
#define BASE_MAX_SPEED_DPS         180.0f
#define BASE_ANGLE_LIMIT_01DEG     3600

/* 0x31 调试脉宽通道的可调范围（任务书 T1：覆盖 500~2500 µs）。
 * 注意与角度通道的软限位（561~2333）是两套范围：前者用于找机械限位，
 * 后者用于正常角度控制，不要混用。 */
#define ARM_DEBUG_PULSE_MIN_US     500U
#define ARM_DEBUG_PULSE_MAX_US     2500U

/* ==========================================================================
 * 七、梯形曲线的加速段占比
 * ==========================================================================
 * 0.2 表示：加速占 20% 时间、匀速 60%、减速 20%。
 * 这个值越大，起步越柔但匀速段越短；0.5 就退化成三角形速度曲线了。
 */
#define ARM_TRAP_ACCEL_RATIO   0.2f

/* ==========================================================================
 * 八、运行状态
 * ==========================================================================
 * 位置舵机的状态，一个关节一份（0 号底座的这一份只用来存上报角度）。
 *   pulse_us        当前输出脉宽（不是命令值，是真写进 CCR 的值）
 *   start_pulse_us  本次运动的起点，Arm_Update 里做线性插值要用
 *   target_pulse_us 本次运动的终点
 *   act_01deg       由当前脉宽反算的角度（开环估算，没有编码器）
 *   tgt_01deg       目标角度（已钳位）
 */
typedef struct {
    float   pulse_us;
    float   start_pulse_us;
    float   target_pulse_us;
    int16_t act_01deg;
    int16_t tgt_01deg;
} ArmJointState;

static ArmJointState s_joint[ARM_JOINT_COUNT];

/* 连续旋转底座的状态。
 * 它没有"当前位置"这个概念，act_01deg 是积分出来的估算值，只用于上报和下次算增量。
 * avg_speed_dps 是"本次运动平均需要多快"，峰值由曲线决定（S 曲线是 1.5 倍）。 */
typedef struct {
    int16_t tgt_01deg;      /* 目标角度（开环） */
    float   act_01deg;      /* 积分出来的估算角度 */
    float   avg_speed_dps;  /* 本次运动需要的平均角速度，°/s */
    int8_t  dir;            /* +1 正转 / -1 反转 / 0 不动 */
} BaseState;

static BaseState s_base;

/* 一次运动的全局参数：四个轴共用同一份时间，所以天然同起同停 */
static bool     s_moving;        /* 是否正在运动 */
static uint32_t s_start_ms;      /* 本次运动开始时刻（来自 1ms 控制节拍） */
static uint16_t s_duration_ms;   /* 本次运动总时长 */
static uint8_t  s_profile;       /* 本次运动的曲线类型 */

/* ==========================================================================
 * 九、内部工具函数
 * ========================================================================== */

/**
 * @brief 浮点四舍五入到 int16
 * @param v 待取整的浮点数
 * @return 最接近的整数
 *
 * 为什么不能直接 (int16_t) 强制转换：C 的浮点转整数是"向零截断"，
 * 1.9 会变成 1、-1.9 会变成 -1，所有角度都会系统性偏小 1 个单位（0.1°），
 * 而且正负不对称。这种偏差很小但会一直存在，标定时查不出来，很恶心。
 */
static int16_t RoundToInt16(float v)
{
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

/**
 * @brief 角度 -> 脉宽（两点式直线方程，带方向）
 *
 *   t = (angle - ang_min) / (ang_max - ang_min)      先把角度归一化到 0~1
 *   dir = +1：pulse = pulse_min + t × (pulse_max - pulse_min)
 *   dir = -1：pulse = pulse_max - t × (pulse_max - pulse_min)   ← 镜像安装
 *
 * 举例（肩，dir=+1）：角度 0° 时 500+(0+900)×2000/1800 = 1500us；
 *                     角度 45°(450) 时 500+(450+900)×1.1111 = 2000us。
 * 举例（肘，dir=-1）：角度 45°(450) 时 2500-(450+900)×1.1111 = 1000us。
 *
 * 注意：底座不能调这个函数。连续旋转舵机的脉宽是速度而不是角度，
 * 硬拿这张表去算是没有物理意义的。
 */
static float Joint_AngleToPulse(const ArmJointCfg *cfg, int16_t angle_01deg)
{
    const float ang_span   = (float)(cfg->ang_max_01deg - cfg->ang_min_01deg);
    const float pulse_span = (float)(cfg->pulse_max_us - cfg->pulse_min_us);
    const float t          = (float)(angle_01deg - cfg->ang_min_01deg) / ang_span;

    if (cfg->dir > 0) {
        return (float)cfg->pulse_min_us + (t * pulse_span);
    }
    return (float)cfg->pulse_max_us - (t * pulse_span);
}

/**
 * @brief 脉宽 -> 角度：上面那个函数的反函数（同样要处理 dir）
 *
 * 为什么需要它：上位机要的是"实际角度"（0x10 帧里的 q_act），
 * 而这里唯一能拿到的是自己写下去的脉宽，所以只能反算。没有编码器，这就是开环。
 *
 * 注意 dir 必须在正反两个方向都自洽：AngleToPulse 用 dir 翻转，
 * PulseToAngle 也要用 dir 翻转，否则上位机看到的实际角会和目标角反号。
 */
static int16_t Joint_PulseToAngle(const ArmJointCfg *cfg, float pulse_us)
{
    const float ang_span   = (float)(cfg->ang_max_01deg - cfg->ang_min_01deg);
    const float pulse_span = (float)(cfg->pulse_max_us - cfg->pulse_min_us);
    float t;

    if (cfg->dir > 0) {
        t = (pulse_us - (float)cfg->pulse_min_us) / pulse_span;
    } else {
        t = ((float)cfg->pulse_max_us - pulse_us) / pulse_span;
    }

    return RoundToInt16((float)cfg->ang_min_01deg + (t * ang_span));
}

/**
 * @brief 把脉宽写进 CCR，并顺便更新开环角度
 *
 * 这里的限幅是"最后一道闸"：上层已经按软限位钳过角度了，理论上到不了这一步，
 * 但插补是浮点运算，极端参数下可能算出 500.0001 或 2499.9999。
 * 舵机不会因为 0.0001us 出问题，但代码里多这 6 行，评审问起来你说得出话。
 */
static void Joint_Apply(const ArmJointCfg *cfg, int i, float pulse_us)
{
    if (pulse_us < (float)cfg->pulse_min_us) {
        pulse_us = (float)cfg->pulse_min_us;
    }
    if (pulse_us > (float)cfg->pulse_max_us) {
        pulse_us = (float)cfg->pulse_max_us;
    }

    s_joint[i].pulse_us  = pulse_us;
    s_joint[i].act_01deg = Joint_PulseToAngle(cfg, pulse_us);

    /* +0.5f 再转整数 = 四舍五入，理由同 RoundToInt16 */
    __HAL_TIM_SET_COMPARE(&htim4, cfg->tim_channel, (uint32_t)(pulse_us + 0.5f));
}

/**
 * @brief 位置曲线 f(p)：把"时间进度"映射成"走了百分之多少"
 *
 * 三种曲线都必须满足：
 *   f(0) = 0，f(1) = 1        —— 起点终点不能错
 *   f'(0) = f'(1) = 0         —— 起步和到位时速度为 0，不甩关节、不砸底座
 *   f' 连续                    —— 相邻两拍的角度增量连续（任务书 T2 明写的要求）
 *
 * ---- S 曲线（smoothstep）----
 *   f(p) = 3p² - 2p³
 *   求导  f'(p) = 6p(1-p)       —— 一条开口向下的抛物线
 *   p=0.5 时最大，f'=1.5；而 ∫₀¹ 6p(1-p) dp = 1（总位移是 1），
 *   所以"峰值速度 = 1.5 × 平均速度"。这个 1.5 后面估时间要用。
 *
 * ---- 梯形曲线 ----
 *   速度先线性升到 1/(1-a)，保持，再线性降到 0（a = 加速段占比 0.2）。
 *   梯形面积 = 1-a，归一化之后：
 *       加速段 f'(p) = p / (a(1-a))
 *       匀速段 f'(p) = 1 / (1-a)          <- 峰值，1.25 倍
 *       减速段 f'(p) = (1-p) / (a(1-a))
 *   对它积分就得到下面的分段位置公式。
 */
static float Profile_Position(uint8_t profile, float p)
{
    const float a = ARM_TRAP_ACCEL_RATIO;

    /* 边界先兜住，避免浮点误差让 p 稍微超出 [0,1] 时算出负数脉宽 */
    if (p <= 0.0f) {
        return 0.0f;
    }
    if (p >= 1.0f) {
        return 1.0f;
    }

    switch (profile) {
    case ARM_PROFILE_TRAPEZOID:
        if (p < a) {
            /* 加速段：对 p/(a(1-a)) 积分 */
            return (p * p) / (2.0f * a * (1.0f - a));
        }
        if (p > (1.0f - a)) {
            /* 减速段：用对称性写，令 r = 1-p，则 f(p) = 1 - f_accel(r) */
            const float r = 1.0f - p;
            return 1.0f - (r * r) / (2.0f * a * (1.0f - a));
        }
        /* 匀速段：对 1/(1-a) 积分，注意前面还有一个加速段剩下的 a/2 */
        return (p - 0.5f * a) / (1.0f - a);

    case ARM_PROFILE_SCURVE:
    default:
        /* 默认就走 S 曲线：未知的 profile 值按最柔和的处理，不会出安全问题 */
        return (3.0f * p * p) - (2.0f * p * p * p);
    }
}

/**
 * @brief 速度曲线 v(p)：就是 Profile_Position 的导数
 *
 * 位置舵机要的是"走到哪"，连续旋转底座要的是"多快"，所以同一套运动要算两个量。
 * 关键性质：v(p) 在 0~1 上的积分等于 1。这条保证底座按 v 转完整段时间后，
 * 转过的角度正好等于目标增量，于是和位置舵机同时出发、同时到位。
 */
static float Profile_VelocityFactor(uint8_t profile, float p)
{
    const float a = ARM_TRAP_ACCEL_RATIO;

    if (p <= 0.0f) {
        /* 阶跃是个例外：它没有"起步"过程，第一拍就得给满速，否则底座不动 */
        return (profile == (uint8_t)ARM_PROFILE_STEP) ? 1.0f : 0.0f;
    }
    if (p >= 1.0f) {
        return 0.0f;                  /* 到位瞬间速度归零，底座停转 */
    }

    switch (profile) {
    case ARM_PROFILE_TRAPEZOID:
        if (p < a) {
            return p / (a * (1.0f - a));
        }
        if (p > (1.0f - a)) {
            return (1.0f - p) / (a * (1.0f - a));
        }
        return 1.0f / (1.0f - a);

    case ARM_PROFILE_SCURVE:
    default:
        return 6.0f * p * (1.0f - p);
    }
}

/**
 * @brief 峰值速度相对平均速度的倍数
 *
 * 用途：duration=0（按最大速度）时，先按平均速度算时间，再乘这个系数，
 * 否则峰值速度会超过标定的最大速度，舵机跟不上，表现为"到不了位"。
 *
 *   阶跃   1.00 倍
 *   梯形   1.25 倍 = 1/(1-0.2)
 *   S曲线  1.50 倍
 */
static float Profile_PeakFactor(uint8_t profile)
{
    if (profile == (uint8_t)ARM_PROFILE_TRAPEZOID) {
        return 1.0f / (1.0f - ARM_TRAP_ACCEL_RATIO);
    }
    if (profile == (uint8_t)ARM_PROFILE_SCURVE) {
        return 1.5f;
    }
    return 1.0f;
}

/**
 * @brief 给连续旋转底座写速度偏置
 * @param offset_us 带符号的偏置，0 = 停，正 = 正转，负 = 反转
 *
 * 注意这是"速度"不是"位置"：写进去之后它会一直按这个速度转，
 * 直到你再写一次 0。所以任何停止的地方都必须显式调用 Base_ApplyOffset(0)。
 * 这是连续旋转舵机最容易出事故的地方——急停忘了停底座，它就会一直转。
 */
static void Base_ApplyOffset(float offset_us)
{
    if (offset_us > BASE_PULSE_OFFSET_MAX_US) {
        offset_us = BASE_PULSE_OFFSET_MAX_US;
    }
    if (offset_us < -BASE_PULSE_OFFSET_MAX_US) {
        offset_us = -BASE_PULSE_OFFSET_MAX_US;
    }

    const float pulse = (float)BASE_PULSE_CENTER_US + offset_us;
    __HAL_TIM_SET_COMPARE(&htim4, BASE_TIM_CHANNEL, (uint32_t)(pulse + 0.5f));
}

/* ==========================================================================
 * 十、对外接口
 * ========================================================================== */

/**
 * @brief 上电初始化
 *
 * 做两件事：
 *   1. 启动四路 PWM 并把脉宽设成零位。位置舵机会自己走到零位，这就是任务书 T3 的
 *      "上电自动回零"。注意它是开环回零：没有限位开关，靠舵机内部电位器定位。
 *   2. 连续旋转底座必须先给 1500us，否则它上电会朝某个方向一直转（很吓人）。
 */
void Arm_Init(void)
{
    /* 1~3 号位置舵机：从 0° 开始（关节中位，夹爪闭合） */
    for (int i = 1; i < (int)ARM_JOINT_COUNT; i++) {
        const ArmJointCfg *cfg = &k_joint_cfg[i];

        s_joint[i].act_01deg       = 0;
        s_joint[i].tgt_01deg       = 0;
        s_joint[i].pulse_us        = Joint_AngleToPulse(cfg, 0);
        s_joint[i].start_pulse_us  = s_joint[i].pulse_us;
        s_joint[i].target_pulse_us = s_joint[i].pulse_us;

        (void)HAL_TIM_PWM_Start(&htim4, cfg->tim_channel);
        Joint_Apply(cfg, i, s_joint[i].pulse_us);
    }

    /* 0 号底座：启动 CH1 后立刻给 1500us，也就是"停" */
    (void)HAL_TIM_PWM_Start(&htim4, BASE_TIM_CHANNEL);
    __HAL_TIM_SET_COMPARE(&htim4, BASE_TIM_CHANNEL, BASE_PULSE_CENTER_US);

    s_joint[ARM_JOINT_BASE].act_01deg       = 0;
    s_joint[ARM_JOINT_BASE].tgt_01deg       = 0;
    s_joint[ARM_JOINT_BASE].pulse_us        = (float)BASE_PULSE_CENTER_US;
    s_joint[ARM_JOINT_BASE].start_pulse_us  = (float)BASE_PULSE_CENTER_US;
    s_joint[ARM_JOINT_BASE].target_pulse_us = (float)BASE_PULSE_CENTER_US;

    s_base.tgt_01deg     = 0;
    s_base.act_01deg     = 0.0f;
    s_base.avg_speed_dps = 0.0f;
    s_base.dir           = 0;

    s_moving = false;
}

/**
 * @brief 下发四个轴的目标角度
 *
 * 四步：
 *   ① 钳位：越界目标截断到软限位，绝不输出超行程脉宽（任务书 T3）
 *   ② 换算：角度 -> 目标脉宽，同时把当前脉宽记成起点
 *   ③ 估时：duration=0 时按标定最大速度算，取四个轴里最慢的那个
 *   ④ 提交：记下开始时刻，等 Arm_Update 去插补
 *
 * 为什么要"取最慢的那个"：四个轴共用同一个 duration，谁需要的平均速度最高，
 * 谁就决定了时间下限。取最大值，其它轴自然走得更慢，于是同时到位（T2）。
 */
void Arm_SetTarget(const int16_t q01deg[ARM_JOINT_COUNT], uint16_t duration_ms, uint8_t profile)
{
    float need_ms_max = 0.0f;   /* 四个轴里最长需要多少毫秒 */
    float peak;

    /* 非法的曲线值按 S 曲线处理，不让上位机的脏数据变成异常动作 */
    if (profile > (uint8_t)ARM_PROFILE_SCURVE) {
        profile = (uint8_t)ARM_PROFILE_SCURVE;
    }
    peak = Profile_PeakFactor(profile);

    /* ---------- 1~3 号位置舵机 ---------- */
    for (int i = 1; i < (int)ARM_JOINT_COUNT; i++) {
        const ArmJointCfg *cfg = &k_joint_cfg[i];
        int16_t target = q01deg[i];

        /* ① 软限位钳位。注意比较的两边都是"角度"，单位一致 */
        if (target < cfg->ang_min_01deg) {
            target = cfg->ang_min_01deg;
        }
        if (target > cfg->ang_max_01deg) {
            target = cfg->ang_max_01deg;
        }

        /* ② 记住目标角度、本拍起点脉宽、目标脉宽 */
        s_joint[i].tgt_01deg       = target;
        s_joint[i].start_pulse_us  = s_joint[i].pulse_us;   /* 从"当前真实输出"出发，不是从上次目标 */
        s_joint[i].target_pulse_us = Joint_AngleToPulse(cfg, target);

        /* ③ 用"角度差"估时间，不要用"脉宽差"：
         *    肩肘是 1.111us/0.1°，夹爪是 0.167us/0.1°，量纲完全不同，
         *    拿脉宽差去比速度会得出荒谬的结果（这正是原版代码的问题之一）。 */
        const float delta_01deg  = fabsf((float)(target - s_joint[i].act_01deg));
        const float speed_per_ms = (float)cfg->max_speed_01deg_s / 1000.0f;
        const float one_ms       = (delta_01deg / speed_per_ms) * peak;
        if (one_ms > need_ms_max) {
            need_ms_max = one_ms;
        }
    }

    /* ---------- 0 号底座（连续旋转） ---------- */
    {
        int16_t target = q01deg[ARM_JOINT_BASE];

        if (target < -BASE_ANGLE_LIMIT_01DEG) {
            target = -BASE_ANGLE_LIMIT_01DEG;
        }
        if (target > BASE_ANGLE_LIMIT_01DEG) {
            target = BASE_ANGLE_LIMIT_01DEG;
        }

        /* 这一行必须有：s_base 是自己的控制状态，s_joint[0] 是上报用的镜像。
         * 少了它，状态帧里的 q1_tgt 会一直停在旧值，直到运动结束才跳一下。 */
        s_joint[ARM_JOINT_BASE].tgt_01deg = target;
        s_base.tgt_01deg = target;

        /* 底座只能控速度，所以要先知道"往哪个方向转、转多少度"。
         * 0.5 的死区：目标跟估算角度差不到 0.05° 就当它不用动，
         * 否则会给一个极小的速度，底座在那儿哼哼但不动，还发热。 */
        const float delta_01deg = (float)target - s_base.act_01deg;
        s_base.dir = (delta_01deg > 0.5f) ? 1 : ((delta_01deg < -0.5f) ? -1 : 0);

        /* 按满速算底座最少需要多少时间；和位置轴一起取最大值 */
        const float delta_deg = fabsf(delta_01deg) * 0.1f;          /* 0.1° -> ° */
        const float base_ms   = (delta_deg / BASE_MAX_SPEED_DPS) * 1000.0f * peak;
        if (base_ms > need_ms_max) {
            need_ms_max = base_ms;
        }
    }

    /* ---------- ④ 统一时间 ---------- */
    if (duration_ms == 0U) {
        /* 至少走一拍，否则 p 永远算不出来，会变成瞬移 */
        if (need_ms_max < (float)ARM_UPDATE_PERIOD_MS) {
            need_ms_max = (float)ARM_UPDATE_PERIOD_MS;
        }
        duration_ms = (uint16_t)(need_ms_max + 0.5f);
    }
    if (duration_ms < ARM_UPDATE_PERIOD_MS) {
        duration_ms = ARM_UPDATE_PERIOD_MS;
    }

    /* 时间定了，反算底座需要的平均角速度：
     *   平均角速度 = 总角度 / 总时间
     * 插补时再乘速度曲线 v(p)，v 的峰值是 peak 倍，所以峰值速度 = 平均 × peak。
     * 只要 duration 是按上面 base_ms 估的，峰值就不会超过 BASE_MAX_SPEED_DPS。 */
    if (s_base.dir != 0) {
        const float delta_deg = fabsf((float)s_base.tgt_01deg - s_base.act_01deg) * 0.1f;
        s_base.avg_speed_dps = delta_deg * 1000.0f / (float)duration_ms;
    } else {
        s_base.avg_speed_dps = 0.0f;
    }

    s_profile     = profile;
    s_duration_ms = duration_ms;
    s_start_ms    = Sys_Time_Ms();
    s_moving      = true;
}

/**
 * @brief 插补一步，上层保证 5ms 调一次
 *
 * 核心就三行数学：
 *     p = (now - t0) / duration      时间进度 0~1
 *     f = 曲线(p)                     位置进度 0~1
 *     pulse = 起点 + (目标 - 起点) × f
 *
 * 为什么用 elapsed 而不是"第几步 / 总步数"：
 *   主循环偶尔会被 USB 中断、串口打印挤掉几拍。用步数的话，丢掉的拍永远补不回来，
 *   运动就会卡在半路；用真实时间的话，下一拍自动按真实时刻对齐，误差不累积。
 *   而且协议里的 duration 字段只有这样才真正生效。
 */
void Arm_Update(void)
{
    float p;
    float f;
    float v;

    if (!s_moving) {
        return;
    }

    const uint32_t elapsed = Sys_Time_Ms() - s_start_ms;

    /* 32 位无符号减法，回绕（约 49 天）后依然正确，不用特殊处理 */
    if ((s_profile == (uint8_t)ARM_PROFILE_STEP) || (s_duration_ms == 0U) ||
        (elapsed >= (uint32_t)s_duration_ms)) {
        p = 1.0f;
    } else {
        p = (float)elapsed / (float)s_duration_ms;
    }

    f = Profile_Position(s_profile, p);         /* 位置舵机要的 */
    v = Profile_VelocityFactor(s_profile, p);   /* 连续旋转底座要的 */

    /* ---------- 1~3 号位置舵机：脉宽按 f 线性插值 ---------- */
    for (int i = 1; i < (int)ARM_JOINT_COUNT; i++) {
        const float pulse = s_joint[i].start_pulse_us +
                            ((s_joint[i].target_pulse_us - s_joint[i].start_pulse_us) * f);
        Joint_Apply(&k_joint_cfg[i], i, pulse);
    }

    /* ---------- 0 号底座：按速度曲线给偏置，然后积分 ----------------------------------
     * 为什么不用 f 而用 v：底座只认速度，f 是"位置进度"，v 才是"速度倍数"。
     * 因为 ∫v dp = 1，转完整段时间后总角度仍然是 Δθ，所以和位置轴同时到位。
     * ------------------------------------------------------------------------------ */
    if (s_base.dir != 0) {
        /* 偏置 = (当前角速度 / 标定满速) × 最大偏置 */
        const float speed_dps = s_base.avg_speed_dps * v * (float)s_base.dir;
        const float offset_us = (speed_dps / BASE_MAX_SPEED_DPS) * BASE_PULSE_OFFSET_MAX_US;

        Base_ApplyOffset(offset_us);

        /* 开环积分：这 5ms 转过的角度 = 角速度 × 时间。
         * speed_dps 单位 °/s，乘 5/1000 得度，再乘 10 转成 0.1°。 */
        s_base.act_01deg += speed_dps * ((float)ARM_UPDATE_PERIOD_MS / 1000.0f) * 10.0f;

        /* 每拍都同步到上报镜像，否则上位机看到底座"不动，最后一拍瞬移"。
         * 这是 s_base 与 s_joint[0] 的双写点，改这里要注意两处一致。 */
        s_joint[ARM_JOINT_BASE].act_01deg = RoundToInt16(s_base.act_01deg);
    } else {
        Base_ApplyOffset(0.0f);
    }

    /* ---------- 收尾 ---------- */
    if (p >= 1.0f) {
        /* 位置舵机：直接写到目标脉宽，消掉浮点残差。
         * 这一步保证"同一目标来回走 10 次，最后都停在同一个 CCR 值上"，
         * 也就是 T1 的重复定位精度。 */
        for (int i = 1; i < (int)ARM_JOINT_COUNT; i++) {
            Joint_Apply(&k_joint_cfg[i], i, s_joint[i].target_pulse_us);
            s_joint[i].act_01deg = s_joint[i].tgt_01deg;
        }

        /* 连续舵机必须显式回 1500us，否则它会按最后一拍的速度一直转下去 */
        Base_ApplyOffset(0.0f);

        /* 开环没有反馈，这里选择"相信舵机执行到位"：把估算角度对齐目标。
         * 不对齐的话，每次的积分残差会累加，转十次之后估算值和真实值能差出一个直角。
         * 真实误差由 T3 的标定试验来评估，不要指望这段代码能修正机械误差。 */
        s_base.act_01deg = (float)s_base.tgt_01deg;
        s_joint[ARM_JOINT_BASE].act_01deg = s_base.tgt_01deg;
        s_joint[ARM_JOINT_BASE].tgt_01deg = s_base.tgt_01deg;

        s_moving = false;
    }
}

/**
 * @brief 立即停止（急停 / 故障态用）
 *
 * 两种舵机的"停"完全不是一回事：
 *   位置舵机：停止插补、脉宽保持不变，它就抱着当前姿态不动（有保持力矩）。
 *   连续旋转：必须写回 1500us，否则它会按最后的速度一直转。这是最容易出事故的地方，
 *             所以急停路径上宁可有冗余，也不能漏。
 */
void Arm_Hold(void)
{
    s_moving = false;
    Base_ApplyOffset(0.0f);
}

/**
 * @brief 取四轴当前角度（开环估算值）
 * @param q01deg 输出数组，顺序为底座/肩/肘/夹爪
 *
 * "实际角"没有编码器可读，只能由当前脉宽反算，所以它是估算值。
 * 状态帧 0x10 的偏移 0~7 用的就是这个数组。
 */
void Arm_GetActPos(int16_t q01deg[ARM_JOINT_COUNT])
{
    for (int i = 0; i < (int)ARM_JOINT_COUNT; i++) {
        q01deg[i] = s_joint[i].act_01deg;
    }
}

/**
 * @brief 取四轴目标角度（已按软限位钳位）
 * @param q01deg 输出数组，顺序同上
 *
 * 注意它返回的是"钳位之后"的目标，也就是机械臂真正会去的角度，
 * 而不是上位机原始下发的值。状态帧 0x10 的偏移 8~15 用的就是这个数组。
 */
void Arm_GetTgtPos(int16_t q01deg[ARM_JOINT_COUNT])
{
    for (int i = 0; i < (int)ARM_JOINT_COUNT; i++) {
        q01deg[i] = s_joint[i].tgt_01deg;
    }
}

/**
 * @brief 调试用：直接把某一路舵机推到指定脉宽（配合 0x31 扩展帧）
 * @param joint    关节编号：0 底座 / 1 肩 / 2 肘 / 3 夹爪
 * @param pulse_us 目标脉宽，µs
 *
 * 与 0x20 角度通道的区别：0x20 走"角度 → 脉宽"的标定映射，肩/肘被软限位
 * 限制在 561~2333 µs；本函数绕过标定直接写 CCR，范围按任务书 T1 的
 * 500~2500 µs 钳位，用于上位机调试页"单路舵机 / 连续渐扫"找机械限位。
 *
 * 写入后把该关节的插补起点与终点都置成这个值，避免下一拍插补把它拉回去。
 */
void Arm_SetPulseDebug(uint8_t joint, uint16_t pulse_us)
{
    uint16_t p = pulse_us;

    if (joint >= (uint8_t)ARM_JOINT_COUNT) {
        return;
    }
    if (p < ARM_DEBUG_PULSE_MIN_US) {
        p = ARM_DEBUG_PULSE_MIN_US;
    }
    if (p > ARM_DEBUG_PULSE_MAX_US) {
        p = ARM_DEBUG_PULSE_MAX_US;
    }

    s_joint[joint].pulse_us        = (float)p;
    s_joint[joint].start_pulse_us  = (float)p;
    s_joint[joint].target_pulse_us = (float)p;

    if (joint == (uint8_t)ARM_JOINT_BASE) {
        __HAL_TIM_SET_COMPARE(&htim4, BASE_TIM_CHANNEL, (uint32_t)p);
        return;
    }

    s_joint[joint].act_01deg = Joint_PulseToAngle(&k_joint_cfg[joint], (float)p);
    __HAL_TIM_SET_COMPARE(&htim4, k_joint_cfg[joint].tim_channel, (uint32_t)p);
}

/**
 * @brief 插补是否还在进行
 * @return true = 正在运动（状态帧 bit3 置 1）
 *
 * 判断依据是 s_moving：Arm_SetTarget 置位，走到 duration 结束或 Arm_Hold 清零。
 */
bool Arm_IsMoving(void)
{
    return s_moving;
}
