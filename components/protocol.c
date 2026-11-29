#include "protocol.h"

#include <string.h>

/* 接收帧队列：解析在 Proto_FeedByte 里完成，应用层用 Proto_PopFrame 取。
 * 队列存在的意义是把“解析”和“处理”解耦，避免在解析到一半时去改机械臂状态。 */
#define PROTO_QUEUE_LEN   8U

typedef enum {
    RX_WAIT_SOF = 0,
    RX_WAIT_TYPE,
    RX_WAIT_LEN,
    RX_WAIT_PAYLOAD,
    RX_WAIT_CRC
} RxState;

static RxState s_state;
static uint8_t s_type;
static uint8_t s_len;
static uint8_t s_idx;
static uint8_t s_payload[PROTO_MAX_PAYLOAD];
static uint8_t s_crc_buf[PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD];

static ProtoFrame s_queue[PROTO_QUEUE_LEN];
static uint8_t s_q_head;
static uint8_t s_q_tail;
static uint8_t s_q_count;

static void PutS16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFU);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

static int16_t GetS16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void Queue_Push(const ProtoFrame *frame)
{
    if (s_q_count >= PROTO_QUEUE_LEN) {
        /* 队列满：丢最旧的一帧，保证新指令（尤其是急停）一定能进来 */
        s_q_tail = (uint8_t)((s_q_tail + 1U) % PROTO_QUEUE_LEN);
        s_q_count--;
    }
    s_queue[s_q_head] = *frame;
    s_q_head = (uint8_t)((s_q_head + 1U) % PROTO_QUEUE_LEN);
    s_q_count++;
}

uint8_t Proto_Crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;

    while (len-- > 0U) {
        crc ^= *data++;
        for (uint8_t i = 0U; i < 8U; i++) {
            crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1) ^ 0x07U)
                                        : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

void Proto_Reset(void)
{
    s_state = RX_WAIT_SOF;
    s_type  = 0U;
    s_len   = 0U;
    s_idx   = 0U;
    s_q_head = 0U;
    s_q_tail = 0U;
    s_q_count = 0U;
}

/**
 * @brief 逐字节解析
 * @note  CRC 错误直接丢帧回到找帧头状态（任务书第 6 节：丢弃该帧，不回复，不计入超时）。
 *        载荷里如果再出现 0xA5 也不会误判，因为长度是固定的，走完长度才校验 CRC。
 */
void Proto_FeedByte(uint8_t byte)
{
    switch (s_state) {
    case RX_WAIT_SOF:
        if (byte == PROTO_SOF) {
            s_crc_buf[0] = byte;
            s_state = RX_WAIT_TYPE;
        } else if ((byte & 0xF0U) == 0x20U) {
            /* 兼容一种上位机的写法：把帧头 0xA5 当成 HID 报告 ID 用掉了，
             * 设备端收到的报文从"类型"字节开始（实测 ArmHost V1.1 就是这样）。
             * 这里补一个虚拟帧头，CRC 会兜底——假帧过不了校验，不会误判。
             * 对正常发送 A5 的上位机没有任何影响。 */
            s_crc_buf[0] = PROTO_SOF;
            s_type       = byte;
            s_crc_buf[1] = byte;
            s_state      = RX_WAIT_LEN;
        }
        break;

    case RX_WAIT_TYPE:
        s_type = byte;
        s_crc_buf[1] = byte;
        s_state = RX_WAIT_LEN;
        break;

    case RX_WAIT_LEN:
        s_len = byte;
        s_crc_buf[2] = byte;
        s_idx = 0U;
        if (s_len > PROTO_MAX_PAYLOAD) {
            s_state = RX_WAIT_SOF;          /* 长度非法，重新找帧头 */
        } else if (s_len == 0U) {
            s_state = RX_WAIT_CRC;
        } else {
            s_state = RX_WAIT_PAYLOAD;
        }
        break;

    case RX_WAIT_PAYLOAD:
        s_payload[s_idx] = byte;
        s_crc_buf[PROTO_HEADER_LEN + s_idx] = byte;
        s_idx++;
        if (s_idx >= s_len) {
            s_state = RX_WAIT_CRC;
        }
        break;

    case RX_WAIT_CRC:
        if (byte == Proto_Crc8(s_crc_buf, (uint16_t)(PROTO_HEADER_LEN + s_len))) {
            ProtoFrame frame;
            frame.type = s_type;
            frame.len  = s_len;
            (void)memcpy(frame.payload, s_payload, s_len);
            Queue_Push(&frame);
        }
        s_state = RX_WAIT_SOF;
        break;

    default:
        s_state = RX_WAIT_SOF;
        break;
    }
}

bool Proto_PopFrame(ProtoFrame *frame)
{
    if (s_q_count == 0U) {
        return false;
    }
    *frame = s_queue[s_q_tail];
    s_q_tail = (uint8_t)((s_q_tail + 1U) % PROTO_QUEUE_LEN);
    s_q_count--;
    return true;
}

uint16_t Proto_BuildFrame(uint8_t *buf, uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (len > PROTO_MAX_PAYLOAD) {
        len = PROTO_MAX_PAYLOAD;
    }

    buf[0] = PROTO_SOF;
    buf[1] = type;
    buf[2] = len;
    if ((payload != NULL) && (len > 0U)) {
        (void)memcpy(&buf[PROTO_HEADER_LEN], payload, len);
    }
    buf[PROTO_HEADER_LEN + len] = Proto_Crc8(buf, (uint16_t)(PROTO_HEADER_LEN + len));

    return (uint16_t)(PROTO_HEADER_LEN + len + 1U);
}

/**
 * @brief 解析 0x20 目标角度帧：4×int16 角度 + uint16 duration + uint8 profile
 * @return false 表示长度不对/类型不对，调用方应当忽略该帧
 */
bool Proto_DecodeTarget(const ProtoFrame *frame, int16_t q01deg[4],
                        uint16_t *duration_ms, uint8_t *profile)
{
    if ((frame->type != (uint8_t)PROTO_MSG_TARGET) ||
        (frame->len != PROTO_TARGET_PAYLOAD_LEN)) {
        return false;
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        q01deg[i] = GetS16(&frame->payload[i * 2U]);
    }
    *duration_ms = (uint16_t)((uint16_t)frame->payload[8] |
                              ((uint16_t)frame->payload[9] << 8));
    *profile = frame->payload[10];

    return true;
}

/**
 * @brief 组 0x10 状态帧（载荷 19 字节，整帧 23 字节）
 * @param pitch_01deg 末端实测俯仰角，没有传感器时填 0
 * @param status      状态位，见 application 层
 * @return 整帧长度（23）
 */
uint8_t Proto_BuildStatus(uint8_t *buf, const int16_t act[4], const int16_t tgt[4],
                          int16_t pitch_01deg, uint8_t status)
{
    uint8_t payload[PROTO_STATUS_PAYLOAD_LEN];

    for (uint8_t i = 0U; i < 4U; i++) {
        PutS16(&payload[i * 2U], act[i]);           /* 偏移 0~7：实际角度 */
    }
    for (uint8_t i = 0U; i < 4U; i++) {
        PutS16(&payload[8U + i * 2U], tgt[i]);      /* 偏移 8~15：目标角度 */
    }
    PutS16(&payload[16], pitch_01deg);              /* 偏移 16：俯仰角 */
    payload[18] = status;                           /* 偏移 18：状态位 */

    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_STATUS,
                                     payload, (uint8_t)PROTO_STATUS_PAYLOAD_LEN);
}

/* 0x24 版本应答：device 固定回 0x01 0x00（任务书 4.6） */
uint8_t Proto_BuildVersion(uint8_t *buf)
{
    uint8_t payload[PROTO_VERSION_PAYLOAD_LEN] = { 0x01U, 0x00U };

    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_VERSION,
                                     payload, (uint8_t)PROTO_VERSION_PAYLOAD_LEN);
}

/* 0x23 心跳应答：原样回发送方的序号 */
uint8_t Proto_BuildHeartbeat(uint8_t *buf, uint8_t seq)
{
    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_HEARTBEAT, &seq, 1U);
}
