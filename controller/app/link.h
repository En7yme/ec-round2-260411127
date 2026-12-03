#ifndef LINK_H
#define LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f1xx_hal.h"

/**
 * @file  link.h
 * @brief 控制盒 → 机械臂的串口链路（A2 的"走同一套协议"环节）
 *
 * 帧格式直接复用仓库里的 components/protocol.c：
 *   0xA5 | type | len | payload | CRC8
 * 也就是说控制盒和机械臂编译的是**同一个源文件**，不是"另写一套长得像的"。
 *
 * 物理连接：USART1 TX(PA9) → 机械臂 USART2 RX(PA3)，外加 GND，共 3 根线。
 */

void Link_Init(UART_HandleTypeDef *huart);

/**
 * @brief 发 0x20 目标角度
 * @param q           四轴目标角（0.1°），顺序：底座/肩/肘/夹爪
 * @param duration_ms 预计运动时间，0 表示按最大速度
 * @param profile     0 阶跃 / 1 梯形 / 2 S 曲线
 * @return true = 已放入发送队列
 */
bool Link_SendTarget(const int16_t q[4], uint16_t duration_ms, uint8_t profile);

/* 发 0x21 模式切换：0 手动 / 1 自动 / 2 回零 / 3 清除故障 */
bool Link_SendMode(uint8_t mode);

/* 发 0x22 急停 */
bool Link_SendEstop(void);

/* 发 0x23 心跳（序号自增） */
bool Link_SendHeartbeat(void);

/* 上一帧是否还在发送（忙时新帧会被丢弃，不阻塞控制节拍） */
bool Link_IsBusy(void);

#endif /* LINK_H */
