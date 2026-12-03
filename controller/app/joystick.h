#ifndef JOYSTICK_H
#define JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>

/**
 * @file  joystick.h
 * @brief 摇杆采样与滤波（A2 的"输入采样 + 滤波"环节）
 *
 * 数据流：
 *   ADC1 + DMA（4 通道循环搬运） → 中值滤波去尖峰 → 一阶低通平滑
 *   → 死区 → 归一化到 −1.0 ~ +1.0
 *
 * 为什么两级滤波：
 *   中值滤波对付"偶发尖峰"（摇杆换向时碳膜接触不良会蹦出几个异常值）；
 *   一阶低通对付"持续的高频抖动"，代价是引入一点相位滞后。
 *   只用低通：一个尖峰会被拉成一段斜坡；只用中值：锯齿抖动去不干净。
 */

/* 绑定 CubeMX 生成的 ADC DMA 缓冲区 */
void Joy_Init(const volatile uint16_t *adc_dma_buf);

/**
 * @brief 上电标定各轴中位
 *
 * 便宜摇杆的中位不一定正好是 2048（个体差异可达 ±100 LSB），
 * 用固定中点 + 死区会压不住，表现为"手松开了机械臂还在慢慢转"。
 * 这里在启动时采一段时间取平均，作为该轴的真实中点。
 *
 * **调用时摇杆必须处于自由回中状态**（上电瞬间不能碰摇杆）。
 */
void Joy_CalibrateCenter(void);

/* 200 Hz 调用一次：做中值与低通，更新内部状态 */
void Joy_Update(void);

/**
 * @brief 取某个轴的归一化值
 * @param axis 0 = 左摇杆 X / 1 = 左摇杆 Y / 2 = 右摇杆 X / 3 = 右摇杆 Y
 * @return −1.0 ~ +1.0，死区内为 0
 */
float Joy_GetAxis(uint8_t axis);

#endif /* JOYSTICK_H */
