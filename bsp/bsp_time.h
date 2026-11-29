#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

/* 1ms 控制节拍：由 TIM3 的更新中断驱动（任务书 T0 要求至少 1 个 1ms 定时器）。
 * 主循环里所有周期任务都以这个计数为唯一时间基准，不要再混用 HAL_GetTick()。 */
void     Sys_Time_Tick(void);   /* 只在 TIM3 中断里调用 */
uint32_t Sys_Time_Ms(void);     /* 返回上电以来的毫秒数，32 位回绕安全 */

#endif /* BSP_TIME_H */
