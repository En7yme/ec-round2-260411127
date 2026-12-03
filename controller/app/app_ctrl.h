#ifndef APP_CTRL_H
#define APP_CTRL_H

/**
 * @file  app_ctrl.h
 * @brief 控制盒应用层入口（A2）
 *
 * 三个周期任务 + 两个按键事件：
 *   200 Hz  摇杆采样 → 速度规划 → 位置积分
 *   20 Hz   发 0x20 目标角度
 *   1 Hz    发 0x23 心跳（保证机械臂不判"心跳超时"）
 *   按键    短按/长按分别对应 回零 / 清故障 / 模式切换 / 急停
 */

void App_Init(void);
void App_Loop(void);

#endif /* APP_CTRL_H */
