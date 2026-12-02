#ifndef APP_TASK_H
#define APP_TASK_H

#include "app_config.h"

#include <stdbool.h>
#include <stdint.h>

/**
 * @file  app_task.h
 * @brief 任务/行为层：状态机、周期调度、协议命令分发
 *
 * 分层关系（任务书 2.3 建议）：
 *   application/  任务与行为：状态机、插补调度、故障处理   <- 本文件
 *   components/   可复用组件：protocol.c（帧编解码）、ringbuf.c
 *   bsp/          板级驱动：arm.c（PWM/插补）、bsp_usb_*.c（传输层）、bsp_time.c（节拍）
 *
 * main.c 里只留两行：App_Init() 和 App_Loop()。
 */

void App_Init(void);
void App_Loop(void);

/**
 * @brief 把传感器的俯仰角与健康状态交给应用层（T4）
 * @param healthy     true = 本次读取成功
 * @param pitch_01deg 俯仰角，0.1°
 *
 * 由 IMU 驱动在 50Hz 任务里调用。实现里做了两件事：
 *   成功时刷新上报用的 pitch 并清除 bit4；
 *   失败时开始计时，连续 1 秒读不到就置 bit4 并进入故障态。
 */
void App_UpdatePitch(bool healthy, int16_t pitch_01deg);

#endif /* APP_TASK_H */
