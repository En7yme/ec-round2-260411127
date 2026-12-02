/**
 * @file    mpu6050.c
 * @brief   MPU6050 六轴传感器驱动：初始化、连读原始数据、俯仰角解算、陀螺零偏校准
 *
 * ==========================================================================
 * 为什么这样读数据
 * ==========================================================================
 * 1. 14 个字节连读（0x3B 起），不要分 7 次读单个轴。
 *    分次读拿到的是不同时刻的样本，拼出来的姿态是"假的"。
 * 2. 寄存器是大端（高字节在前），而我们的协议帧是小端——两套字节序，
 *    分别写清楚，别互相抄。
 * 3. I2C 读是阻塞的，超时给 3ms。给太大会在 SDA 被拉死时拖住控制节拍；
 *    给太小又会误判正常的总线抖动。
 *
 * ==========================================================================
 * 俯仰角是怎么算的
 * ==========================================================================
 * 静止时加速度计测到的就是重力在各轴上的投影，所以：
 *
 *     pitch = atan2(ax, -az)   → 再做两点线性标定，得到相对水平面的仰角
 *
 *   - 加速度计测的是比力，轴向朝上读数为正，所以抬头为正；
 *   - 用 atan2 而不是 asin：asin 在 ±90° 附近对噪声极其敏感，且分不清前后倾；
 *   - 第二个参数用 −az 而不是 sqrt(ay²+az²)：后者恒为非负，输出被锁死在 ±90°，
 *     手臂转过竖直后读数会折返（表现为"pitch 到不了 90"）；
 *   - 用加速度计而不是陀螺积分：陀螺会漂移，加速度计静态准。
 *
 * ==========================================================================
 * 关于陀螺零偏
 * ==========================================================================
 * 任务书 T4 要求"完成静止零偏校准"。上电后静止 5 秒，把陀螺三轴的输出
 * 累加求均值，得到零偏；上报 0x30 时从角速度里减掉它。
 *
 * 姿态解算只用加速度计：验收是"静止时比角度"，加速度计静态准、不漂，
 * 单轴方案已满足指标。陀螺积分会漂，不适合做长时间姿态源，
 * 因此只用于零偏校准与调试观测，不参与角解算。
 */
#include "mpu6050.h"

#include <math.h>
#include <string.h>

/* ---------------- 寄存器地址 ---------------- */
#define REG_SMPLRT_DIV      0x19U   /* 采样率分频：1kHz / (1 + 值) */
#define REG_CONFIG          0x1AU   /* 数字低通滤波 DLPF */
#define REG_GYRO_CONFIG     0x1BU   /* 陀螺量程 */
#define REG_ACCEL_CONFIG    0x1CU   /* 加速度量程 */
#define REG_ACCEL_XOUT_H    0x3BU   /* 数据起始寄存器（连读 14 字节） */
#define REG_PWR_MGMT_1      0x6BU   /* 电源管理（上电默认睡眠，必须唤醒） */

/* ---------------- 编译期参数 ---------------- */

/* I2C 单次传输超时（ms）。SDA 挂死时最多阻塞这么久 */
#define MPU6050_I2C_TIMEOUT_MS    3U

/* 一次连读的字节数：加速度 6 + 温度 2 + 陀螺 6 */
#define MPU6050_BURST_LEN         14U

/* 零偏校准样本数：50Hz 下 250 个 = 5 秒（与上位机文档 12.3 节建议的"静止 5 秒"一致） */
#define MPU6050_CAL_SAMPLES       250U

/* 未就绪时的重试间隔：50Hz 下 50 个 tick = 1 秒。
 * 接好线之后不用重新烧录，1 秒内会自动重新探测。 */
#define MPU6050_REPROBE_TICKS     50U

/* 俯仰角方向：X 轴"抬头"为正是约定方向。
 * 若传感器是反向粘的（X 朝肘），读数会整体反号，把 +1.0f 改成 -1.0f。
 * 判据：手持模块，把 +X 那一端抬起，读数应该是变大的。 */
#define MPU6050_PITCH_SIGN        (+1.0f)

/* 安装零位偏置（度）——标定方法见下，默认 0。
 *
 * 注意 atan2 的第二个参数是 sqrt(...)，恒为非负，所以本公式的输出范围只有
 * **−90° ~ +90°**（方向仰角）。这意味着：
 *   - 不能用一个很大的常数去"补偿"安装朝向，那样会把读数推出物理范围；
 *   - 正确做法是把传感器转正，让它的 X 轴与前臂平行，
 *     使"前臂水平时读数为 0、抬起 30° 时读数为 30"。
 *
 * 标定步骤：
 *   1. 前臂摆到水平（用水平仪或目测），读原始 pitch，记为 off0；
 *   2. 把下面的常数设成 -off0，重新烧录；
 *   3. 再把前臂抬到 30°，确认读数 ≈ +30（偏差 >3° 说明轴向还有夹角，继续转传感器）。
 *
 * 标定记录（2026-12-01，肩固定 90°，肘 0~70° 共 8 个静止点，各取 |g|≈1g 的样本）：
 *   实测 pitch 比关节角系统性高 19.4°（各点 14.8 / 23.8 / 22.9 / 22.3 / 19.1 / 20.0 / 18.6 / 13.6），
 *   补偿后残差在 20~50° 段 ≤3.5°，0~70° 段 ≤5.7°。
 *   70° 以上进入 atan2 折叠区（读数被折回），该偏置只在 0~70° 有效。
 *   若把传感器绕自身 Z 轴再转约 19°，可去掉这个偏置并把有效范围扩到 90°。 */
/* 俯仰角标定（两点线性：零点 + 增益），实测于 2026-12-02，肩固定 90°：
 *
 *   肘=0°（前臂水平）  原始 atan2(ax,-az) = 23.1°
 *   肘=90°（前臂竖直） 原始 = 107.5°
 *   肘=180°（前臂朝下）原始 = 182.4°
 *
 * 原始读数随肘角单调变化，总行程 159.3° 对应真实 180°（机械传动增益 0.885，
 * 来自连杆与舵机，属于系统特性）。增益取 1.108 而非 1.130，是让 90° 与 180°
 * 两端的残差对称（各约 ±3.5°），而不是把误差全堆在一端。
 *
 * 若重新安装传感器或改连杆，必须重新测这三个点并改这两个常数。 */
#define MPU6050_PITCH_OFFSET_DEG  (23.1f)
#define MPU6050_PITCH_GAIN        (1.108f)

/* ---------------- 内部状态 ---------------- */
static I2C_HandleTypeDef *s_hi2c;        /* 保存 I2C 句柄，避免每层都传参 */
static bool     s_ready;                 /* 器件是否在线且初始化成功 */
static uint8_t  s_addr_7bit;             /* 探测成功的 7 位地址（0x68 或 0x69） */
static uint16_t s_reprobe_cnt;           /* 未就绪时的重试计数 */
static int16_t  s_pitch_01deg;           /* 最近一次解算的俯仰角（0.1°） */
static Mpu6050Raw s_last_raw;            /* 最近一次成功读取的原始数据（0x30 用） */
static bool       s_have_raw;            /* 是否成功读到过数据 */
static float      s_raw_prev_deg;        /* 上一拍的未标定角度，用于 atan2 解缠 */
static bool       s_raw_prev_valid;      /* 上一拍角度是否有效 */

static bool     s_calibrating;           /* 是否正在做零偏校准 */
static uint16_t s_cal_count;             /* 已采样的样本数 */
static int32_t  s_gyro_sum[3];           /* 陀螺三轴累加 */
static float    s_gyro_bias[3];          /* 校准得到的零偏（原始 LSB） */

/**
 * @brief 四舍五入到 int16
 * @param v 浮点值
 * @return 最接近的整数
 *
 * 直接强转是"向零截断"，负角度会系统性偏大、正角度偏小，
 * 让 -0.4° 和 +0.4° 都变成 0，看起来像有死区。
 */
static int16_t Mpu_RoundToInt16(float v)
{
    return (int16_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

/**
 * @brief 写一个 8 位寄存器
 * @param reg 寄存器地址
 * @param val 要写入的值
 * @return true = 写入成功
 */
static bool Mpu_WriteReg(uint8_t reg, uint8_t val)
{
    return (HAL_I2C_Mem_Write(s_hi2c, (uint16_t)(s_addr_7bit << 1U), reg,
                              I2C_MEMADD_SIZE_8BIT, &val, 1U,
                              MPU6050_I2C_TIMEOUT_MS) == HAL_OK);
}

/**
 * @brief 探测器件并写入配置（不含延时，可在运行期反复调用）
 * @return true = 器件在线且配置成功
 *
 * 依次尝试 0x68 和 0x69 两个地址：
 *   0x68 = AD0 接地（正常接法）
 *   0x69 = AD0 接 3.3V 或悬空且模块没有下拉
 * 这样即使 AD0 忘了接地，驱动也能自己找到器件。
 *
 * 之所以拆出来单独成函数，是为了让 Mpu6050_Update() 在未就绪时能重试——
 * 接线松了又插回去，不用重新烧录就能恢复。
 */
static bool Mpu_Config(void)
{
    static const uint8_t k_addr_list[2] = { 0x68U, 0x69U };

    s_ready     = false;
    s_addr_7bit = 0U;

    for (uint8_t i = 0U; i < 2U; i++) {
        if (HAL_I2C_IsDeviceReady(s_hi2c, (uint16_t)(k_addr_list[i] << 1U),
                                  2U, 20U) == HAL_OK) {
            s_addr_7bit = k_addr_list[i];
            break;
        }
    }
    if (s_addr_7bit == 0U) {
        return false;       /* 两个地址都没人应答：线、电源或共地有问题 */
    }

    /* 顺序不能乱：先唤醒，再配量程，最后配采样率和滤波。
     * 上电默认是睡眠模式，不唤醒的话后面所有配置都写不进去。 */
    if (!Mpu_WriteReg(REG_PWR_MGMT_1, 0x00U)) {
        return false;
    }
    (void)Mpu_WriteReg(REG_ACCEL_CONFIG, 0x00U);     /* 加速度 ±2g */
    (void)Mpu_WriteReg(REG_GYRO_CONFIG, 0x00U);      /* 陀螺 ±250°/s */
    (void)Mpu_WriteReg(REG_SMPLRT_DIV, 0x09U);       /* 1kHz/(1+9) = 100Hz */
    (void)Mpu_WriteReg(REG_CONFIG, 0x03U);           /* DLPF 44Hz，滤舵机抖动 */

    s_ready = true;
    return true;
}

void Mpu6050_Init(I2C_HandleTypeDef *hi2c)
{
    s_hi2c        = hi2c;
    s_addr_7bit   = 0U;
    s_reprobe_cnt = 0U;
    s_calibrating = false;
    s_cal_count   = 0U;
    memset(s_gyro_sum, 0, sizeof(s_gyro_sum));
    memset(s_gyro_bias, 0, sizeof(s_gyro_bias));

    if (s_hi2c == NULL) {
        return;
    }

    (void)Mpu_Config();

    /* 只在初始化时等一次，让传感器输出稳定；运行期重试不带延时，
     * 否则会阻塞控制节拍。 */
    HAL_Delay(50U);
}

bool Mpu6050_IsReady(void)
{
    return s_ready;
}

/**
 * @brief 一次连读 14 字节原始数据
 * @param raw 输出
 * @return true = 读取成功
 *
 * MPU6050 内部寄存器是大端：高字节在低地址。
 * 所以拼装顺序是 (buf[0] << 8) | buf[1]，不要写成小端那样。
 */
bool Mpu6050_ReadRaw(Mpu6050Raw *raw)
{
    uint8_t buf[MPU6050_BURST_LEN];

    if ((!s_ready) || (raw == NULL)) {
        return false;
    }

    if (HAL_I2C_Mem_Read(s_hi2c, (uint16_t)(s_addr_7bit << 1U),
                         REG_ACCEL_XOUT_H, I2C_MEMADD_SIZE_8BIT,
                         buf, MPU6050_BURST_LEN, MPU6050_I2C_TIMEOUT_MS) != HAL_OK) {
        return false;
    }

    raw->ax   = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
    raw->ay   = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
    raw->az   = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
    raw->temp = (int16_t)(((uint16_t)buf[6]  << 8) | buf[7]);
    raw->gx   = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
    raw->gy   = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
    raw->gz   = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

    return true;
}

void Mpu6050_StartCalibration(void)
{
    s_calibrating = true;
    s_cal_count   = 0U;
    s_gyro_sum[0] = 0;
    s_gyro_sum[1] = 0;
    s_gyro_sum[2] = 0;
}

bool Mpu6050_IsCalibrating(void)
{
    return s_calibrating;
}

void Mpu6050_GetGyroBias(float bias[3])
{
    if (bias == NULL) {
        return;
    }
    bias[0] = s_gyro_bias[0];
    bias[1] = s_gyro_bias[1];
    bias[2] = s_gyro_bias[2];
}

/**
 * @brief 读一次数据、必要时累加校准样本、解算俯仰角
 * @return true = 本次 I2C 读取成功
 *
 * 调用方（application 层）用返回值判断传感器健康，
 * 连续失败 1 秒就进故障态——那段逻辑在 App_UpdatePitch() 里，已经写好了。
 */
bool Mpu6050_Update(void)
{
    Mpu6050Raw raw;
    float ax, az;
    float pitch_deg;

    /* 还没探测到器件：每秒重试一次。
     * 这样"线松了 → 插回去"不用重新烧录，1 秒内就能恢复通信。 */
    if (!s_ready) {
        if (++s_reprobe_cnt >= MPU6050_REPROBE_TICKS) {
            s_reprobe_cnt = 0U;
            (void)Mpu_Config();
        }
        if (!s_ready) {
            return false;
        }
    }

    if (!Mpu6050_ReadRaw(&raw)) {
        return false;
    }

    s_last_raw = raw;
    s_have_raw = true;

    /* ---- 零偏校准：静止时陀螺的读数就是零偏 ---- */
    if (s_calibrating) {
        s_gyro_sum[0] += raw.gx;
        s_gyro_sum[1] += raw.gy;
        s_gyro_sum[2] += raw.gz;
        s_cal_count++;

        if (s_cal_count >= MPU6050_CAL_SAMPLES) {
            s_gyro_bias[0] = (float)s_gyro_sum[0] / (float)s_cal_count;
            s_gyro_bias[1] = (float)s_gyro_sum[1] / (float)s_cal_count;
            s_gyro_bias[2] = (float)s_gyro_sum[2] / (float)s_cal_count;
            s_calibrating = false;
        }
    }

    /* ---- 加速度计解算倾角 ---- */
    ax = (float)raw.ax / MPU6050_ACCEL_LSB_PER_G;
    az = (float)raw.az / MPU6050_ACCEL_LSB_PER_G;

    /* 用带符号的 atan2(ax, -az)，而不是 atan2(ax, sqrt(ay²+az²))：
     * 后者的分母恒为非负，输出被锁死在 −90°~+90°，手臂转过竖直后读数会折返，
     * 表现就是"pitch 到不了 90"。实测转轴≈传感器 Y 轴（ay 始终只有数十 mg），
     * 所以用 XZ 平面内的带符号角度，范围 −180°~+180°，全程单调。 */
    pitch_deg = atan2f(ax, -az) * 57.29578f;

    /* 解缠：atan2 在 ±180° 处会跳变（例如 182° 变成 −178°）。
     * 相邻两拍间隔 20ms，手臂不可能转过 180°，所以选与上一拍最接近的分支即可。 */
    if (s_raw_prev_valid) {
        while ((pitch_deg - s_raw_prev_deg) > 180.0f) {
            pitch_deg -= 360.0f;
        }
        while ((pitch_deg - s_raw_prev_deg) < -180.0f) {
            pitch_deg += 360.0f;
        }
    }
    s_raw_prev_deg   = pitch_deg;
    s_raw_prev_valid = true;

    pitch_deg = (pitch_deg - MPU6050_PITCH_OFFSET_DEG) * MPU6050_PITCH_GAIN;
    pitch_deg *= MPU6050_PITCH_SIGN;

    /* 前臂仰角在 -180°~+180° 之间都合理（能竖起来也能垂下去），
     * 超出这个范围说明数据异常（传感器掉了或剧烈振动），限幅一下，
     * 避免把离谱的数字报到上位机去画图。 */
    if (pitch_deg > 180.0f) {
        pitch_deg = 180.0f;
    }
    if (pitch_deg < -180.0f) {
        pitch_deg = -180.0f;
    }

    s_pitch_01deg = Mpu_RoundToInt16(pitch_deg * 10.0f);

    return true;
}

int16_t Mpu6050_GetPitch01deg(void)
{
    return s_pitch_01deg;
}

bool Mpu6050_GetLastRaw(Mpu6050Raw *raw)
{
    if ((raw == NULL) || (!s_have_raw)) {
        return false;
    }
    *raw = s_last_raw;
    return true;
}
