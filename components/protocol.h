#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

/**
 * 通讯协议 V1.0（任务书附件一）
 *
 *  偏移 0   SOF       0xA5
 *  偏移 1   帧类型    见 ProtoMsgId
 *  偏移 2   载荷长度 N（不含帧头、类型、CRC）
 *  偏移 3   payload   N 字节，多字节字段一律小端
 *  偏移 3+N CRC8      对本帧第 0 字节到第 3+N-1 字节逐字节计算（多项式 0x07，初值 0）
 *
 * 这一层只管“字节 <-> 帧”，完全不知道数据是从 CDC 还是 Custom HID 来的。
 * 换传输链路时，本文件不需要改动（任务书 4.2）。
 */
#define PROTO_SOF               0xA5U
#define PROTO_MAX_PAYLOAD       32U
#define PROTO_HEADER_LEN        3U
#define PROTO_FRAME_MAX_LEN     (PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD + 1U)

/* 各消息的载荷长度，调试时能一眼看出是不是上位机发错了 */
#define PROTO_STATUS_PAYLOAD_LEN     19U
#define PROTO_TARGET_PAYLOAD_LEN     11U
#define PROTO_MODE_PAYLOAD_LEN        1U
#define PROTO_ESTOP_PAYLOAD_LEN       1U
#define PROTO_HEARTBEAT_PAYLOAD_LEN   1U
#define PROTO_VERSION_PAYLOAD_LEN     2U

typedef enum {
    PROTO_MSG_STATUS    = 0x10,   /* 设备 -> 上位机，建议 20~50Hz */
    PROTO_MSG_TARGET    = 0x20,   /* 上位机 -> 设备，建议 20Hz */
    PROTO_MSG_MODE      = 0x21,   /* 上位机 -> 设备，事件触发 */
    PROTO_MSG_ESTOP     = 0x22,   /* 上位机 -> 设备，事件触发 */
    PROTO_MSG_HEARTBEAT = 0x23,   /* 双向，1Hz */
    PROTO_MSG_VERSION   = 0x24    /* 双向，连接时一次 */
} ProtoMsgId;

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} ProtoFrame;

/* ---- 解析：喂字节、取帧 ---- */
void Proto_Reset(void);
void Proto_FeedByte(uint8_t byte);          /* 传输层每收到一个字节就调一次 */
bool Proto_PopFrame(ProtoFrame *frame);     /* 主循环取一帧，非阻塞，没帧返回 false */

/* ---- 组帧 ---- */
uint8_t  Proto_Crc8(const uint8_t *data, uint16_t len);
uint16_t Proto_BuildFrame(uint8_t *buf, uint8_t type, const uint8_t *payload, uint8_t len);

/* ---- 载荷编解码 ---- */
bool Proto_DecodeTarget(const ProtoFrame *frame, int16_t q01deg[4],
                        uint16_t *duration_ms, uint8_t *profile);
uint8_t Proto_BuildStatus(uint8_t *buf, const int16_t act[4], const int16_t tgt[4],
                          int16_t pitch_01deg, uint8_t status);
uint8_t Proto_BuildVersion(uint8_t *buf);
uint8_t Proto_BuildHeartbeat(uint8_t *buf, uint8_t seq);

#endif /* PROTOCOL_H */
