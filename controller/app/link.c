/**
 * @file    link.c
 * @brief   控制盒 → 机械臂的串口发送，非阻塞
 *
 * 为什么用 HAL_UART_Transmit_IT 而不是阻塞版：
 *   一帧 0x20 是 15 字节，115200 下约 1.3 ms。如果阻塞发送，就会把 200 Hz
 *   的控制节拍（5 ms）顶掉四分之一；用中断发送则只是"丢给硬件"，立即返回。
 *
 * 忙时策略：直接丢弃新帧，不排队——控制盒的目标是周期刷新的，旧帧没价值。
 */
#include "link.h"

#include "protocol.h"

/* 单帧最长：0x20 的 15 字节，留余量 */
#define LINK_BUF_SIZE        32U

static UART_HandleTypeDef *s_huart;
static uint8_t  s_buf[LINK_BUF_SIZE];
static bool     s_busy;
static uint8_t  s_beat_seq;

void Link_Init(UART_HandleTypeDef *huart)
{
    s_huart    = huart;
    s_busy     = false;
    s_beat_seq = 0U;
}

bool Link_IsBusy(void)
{
    return s_busy;
}

/**
 * @brief 组帧并启动中断发送
 * @return true = 已发出；false = 串口未初始化或上一帧还在发
 *
 * 注意：s_buf 是静态的，中断发送期间不能被覆盖，所以用 s_busy 挡住后续调用。
 */
static bool Link_SendFrame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    uint16_t total;

    if ((s_huart == NULL) || s_busy) {
        return false;
    }

    total = Proto_BuildFrame(s_buf, type, payload, len);
    if ((total == 0U) || (total > LINK_BUF_SIZE)) {
        return false;
    }

    s_busy = true;
    if (HAL_UART_Transmit_IT(s_huart, s_buf, total) != HAL_OK) {
        s_busy = false;
        return false;
    }
    return true;
}

bool Link_SendTarget(const int16_t q[4], uint16_t duration_ms, uint8_t profile)
{
    uint8_t payload[PROTO_TARGET_PAYLOAD_LEN];

    if (q == NULL) {
        return false;
    }

    /* 载荷 11 字节：4×int16 角度（小端）+ uint16 duration + uint8 profile */
    for (uint8_t i = 0U; i < 4U; i++) {
        payload[i * 2U]      = (uint8_t)((uint16_t)q[i] & 0xFFU);
        payload[i * 2U + 1U] = (uint8_t)(((uint16_t)q[i] >> 8) & 0xFFU);
    }
    payload[8]  = (uint8_t)(duration_ms & 0xFFU);
    payload[9]  = (uint8_t)((duration_ms >> 8) & 0xFFU);
    payload[10] = profile;

    return Link_SendFrame((uint8_t)PROTO_MSG_TARGET, payload,
                          (uint8_t)PROTO_TARGET_PAYLOAD_LEN);
}

bool Link_SendMode(uint8_t mode)
{
    return Link_SendFrame((uint8_t)PROTO_MSG_MODE, &mode, 1U);
}

bool Link_SendEstop(void)
{
    const uint8_t one = 1U;

    return Link_SendFrame((uint8_t)PROTO_MSG_ESTOP, &one, 1U);
}

bool Link_SendHeartbeat(void)
{
    s_beat_seq++;
    return Link_SendFrame((uint8_t)PROTO_MSG_HEARTBEAT, &s_beat_seq, 1U);
}

/**
 * @brief 串口发送完成回调：释放缓冲
 * @note  这个回调由 HAL 在中断里调用。整个工程只有这里用到 UART 发送中断，
 *        所以可以直接定义，不会和其他文件冲突。
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == s_huart) {
        s_busy = false;
    }
}
