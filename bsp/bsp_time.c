#include "bsp_time.h"

/* 32 位对齐变量的读写在 Cortex-M4 上是原子的，中断里 ++、主循环里读是安全的。
 * 唯一要注意的是“读两次做差”必须用无符号减法，这样回绕后依然正确。 */
static volatile uint32_t s_tick_ms;

void Sys_Time_Tick(void)
{
    s_tick_ms++;
}

uint32_t Sys_Time_Ms(void)
{
    return s_tick_ms;
}
