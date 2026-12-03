#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f4xx_hal.h"

/**
 * @file  bsp_uart.h
 * @brief 调试串口（USART2）的最小封装：初始化、阻塞发送、简易 printf
 *
 * 只用于"开机打一行自检信息"这类一次性调试输出，不参与实时控制。
 * 115200 8N1 下每个字符约 87µs，一行 80 字符要 7ms——绝不能放进 200Hz
 * 控制循环里，否则一次打印会吃掉 1.4 个控制周期。
 *
 * 接线：PA2 = TX、PA3 = RX，接 USB-TTL（CH340/CP2102）或 ST-Link 虚拟串口，
 * 串口助手设 115200 / 8N1 / 无流控。
 */

/* 绑定 CubeMX 生成的串口句柄（&huart2），之后才能发送 */
void Bsp_Uart_Init(UART_HandleTypeDef *huart);

/* 是否已经绑定句柄（没绑定时所有发送都是空操作，不会崩） */
bool Bsp_Uart_IsReady(void);

/* 阻塞发送一个字符串（不含结尾 0） */
void Bsp_Uart_Write(const char *text);

/* 阻塞发送格式化字符串，长度上限 159 字节 */
void Bsp_Uart_Printf(const char *fmt, ...);

/**
 * @brief 启动中断接收（A2：接控制盒）
 *
 * 逐字节中断接收 → 环形缓冲，主循环用 Bsp_Uart_RxPop() 取。
 * 与发送共用一个句柄：TX 用于开机自检打印，RX 用于接收控制盒的协议帧，
 * 两个方向互不影响。
 */
void Bsp_Uart_StartRx(void);

/* 从接收环形缓冲取一个字节；没有数据返回 false */
bool Bsp_Uart_RxPop(uint8_t *byte);

#endif /* BSP_UART_H */
