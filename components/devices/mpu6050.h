#ifndef MPU6050_H
#define MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

/**
 * @file  mpu6050.h
 * @brief MPU6050 六轴传感器驱动（I2C，仅主机轮询方式）
 *
 * 接线（GY-521 模块）：
 *   VCC -> 3.3V      GND -> GND
 *   SCL -> PB10      SDA -> PB3      AD0 -> GND（地址 0x68）
 *
 * 这个模块只做三件事：
 *   1. 初始化并探测器件是否存在；
 *   2. 一次连读 14 字节原始数据（加速度 6 + 温度 2 + 陀螺 6）；
 *   3. 用加速度计解算俯仰角，并在静止时校准陀螺零偏。
 *
 * 它不认识机械臂，也不认识协议帧——角度给 application 层用，
 * 由 App_UpdatePitch() 塞进 0x10 状态帧的 pitch 字段。
 */

/* 7 位从机地址（AD0 接地）。HAL 用的是 8 位地址，调用时要左移一位 */
#define MPU6050_ADDR_7BIT         0x68U

/* 默认量程下的灵敏度，用来把原始值换算成物理量 */
#define MPU6050_ACCEL_LSB_PER_G   16384.0f   /* ±2g   -> 16384 LSB/g */
#define MPU6050_GYRO_LSB_PER_DPS  131.0f     /* ±250°/s -> 131 LSB/(°/s) */

/* 一帧原始数据 */
typedef struct {
    int16_t ax;     /* 加速度，±2g 时 16384 表示 1g */
    int16_t ay;
    int16_t az;
    int16_t temp;   /* 温度原始值：°C = temp / 340 + 36.53 */
    int16_t gx;     /* 角速度，±250°/s 时 131 表示 1°/s */
    int16_t gy;
    int16_t gz;
} Mpu6050Raw;

/* 初始化并探测器件。必须在 MX_I2C2_Init() 之后调用 */
void Mpu6050_Init(I2C_HandleTypeDef *hi2c);

/* 初始化是否成功（器件在线）。false 表示没接、接反或总线有问题 */
bool Mpu6050_IsReady(void);

/**
 * @brief 读一次数据并更新内部俯仰角
 * @return true = 本次 I2C 读取成功；false = 通信失败
 *
 * 建议 50Hz 调用（20ms 一次）。一次 14 字节读在 400kHz 下约 315µs，
 * 放在 50Hz 任务是 1.6% 的 CPU，放在 200Hz 会插到插补中间，没必要。
 */
bool Mpu6050_Update(void);

/* 取最近一次解算出的俯仰角，单位 0.1° */
int16_t Mpu6050_GetPitch01deg(void);

/* 只读原始数据，不做解算（调试用） */
bool Mpu6050_ReadRaw(Mpu6050Raw *raw);

/* 取最近一次成功读取的原始数据（0x30 调试帧用）；还没读到过返回 false */
bool Mpu6050_GetLastRaw(Mpu6050Raw *raw);

/* 开始静止零偏校准：累加 3 秒的陀螺输出求均值。校准期间机械臂必须静止 */
void Mpu6050_StartCalibration(void);

/* 是否正在校准 */
bool Mpu6050_IsCalibrating(void);

/* 取校准得到的陀螺零偏（单位：原始 LSB） */
void Mpu6050_GetGyroBias(float bias[3]);

#endif /* MPU6050_H */
