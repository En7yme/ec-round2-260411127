/**
 * @file    bsp_uart.c
 * @brief   调试串口（USART2）的最小封装
 *
 * 为什么不用 printf 重定向：
 *   1. printf 会拖进 newlib 的整套格式化代码，而这里只需要一行固定格式；
 *   2. CubeMX 生成的 syscalls.c 里已经有一个弱定义的 _write，重定向要改它，
 *      重新生成代码时容易被覆盖；
 *   3. vsnprintf 到自建缓冲区再整块发送，长度可控，不会因为格式化出错
 *      而卡在中断里。
 *
 * 阻塞发送的代价：115200 下 1 字节约 87µs。只在开机打一行，7ms 可以接受；
 * 严禁放进周期任务。
 */
#include "bsp_uart.h"

#include "ringbuf.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* 一行自检信息约 70 字节，160 留足余量 */
#define BSP_UART_BUF_SIZE        160U

/* 160 字节 @115200 约 14ms，给 100ms 足够；超时只是放弃发送，不会死等 */
#define BSP_UART_TX_TIMEOUT_MS   100U

/* 接收环形缓冲：控制盒 20Hz 发 15 字节，256 字节能吸收好几秒的突发 */
#define BSP_UART_RX_RING_SIZE    256U

static UART_HandleTypeDef *s_huart;   /* 由 Bsp_Uart_Init 绑定 */

/* ---- 接收侧 ---- */
static uint8_t  s_rx_storage[BSP_UART_RX_RING_SIZE];
static RingBuf  s_rx_ring;
static uint8_t  s_rx_byte;            /* 单字节中断接收的落脚点 */
static bool     s_rx_started;

void Bsp_Uart_Init(UART_HandleTypeDef *huart)
{
    s_huart = huart;
}

bool Bsp_Uart_IsReady(void)
{
    return (s_huart != NULL);
}

void Bsp_Uart_Write(const char *text)
{
    if ((s_huart == NULL) || (text == NULL)) {
        return;
    }
    (void)HAL_UART_Transmit(s_huart, (uint8_t *)text, (uint16_t)strlen(text),
                            BSP_UART_TX_TIMEOUT_MS);
}

void Bsp_Uart_Printf(const char *fmt, ...)
{
    char buf[BSP_UART_BUF_SIZE];
    va_list ap;
    int n;

    if ((s_huart == NULL) || (fmt == NULL)) {
        return;
    }

    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return;                     /* 格式化失败 */
    }
    if (n > (int)(sizeof(buf) - 1U)) {
        n = (int)(sizeof(buf) - 1U); /* 被截断时只发实际写进去的部分 */
    }

    (void)HAL_UART_Transmit(s_huart, (uint8_t *)buf, (uint16_t)n,
                            BSP_UART_TX_TIMEOUT_MS);
}

void Bsp_Uart_StartRx(void)
{
    if ((s_huart == NULL) || s_rx_started) {
        return;
    }

    RingBuf_Init(&s_rx_ring, s_rx_storage, BSP_UART_RX_RING_SIZE);
    s_rx_started = true;
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
}

bool Bsp_Uart_RxPop(uint8_t *byte)
{
    return RingBuf_Pop(&s_rx_ring, byte);
}

/**
 * @brief 接收到 1 字节：入环形缓冲，然后立刻重新挂接收
 * @note  这个函数在中断上下文里执行，只做搬运，不做解析。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == s_huart) {
        (void)RingBuf_Push(&s_rx_ring, s_rx_byte);
        (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
    }
}

/**
 * @brief 串口错误（溢出/噪声/帧错误）：重新挂接收
 * @note  HAL 在出错时会中止接收；不重新挂的话，串口从此再也收不到数据。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == s_huart) {
        (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1U);
    }
}
