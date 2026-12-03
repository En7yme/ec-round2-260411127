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
#define PROTO_SENSOR_PAYLOAD_LEN     16U   /* 4 组 int16：加速度、陀螺、温度、俯仰 */
#define PROTO_CALIB_PAYLOAD_LEN       1U   /* 0x01 开始 / 0x00 进行中 / 0x01 完成 / 0x02 失败 */
#define PROTO_PULSE_PAYLOAD_LEN       4U   /* servo u8 + pulse u16 + flags u8 */

typedef enum {
    PROTO_MSG_STATUS    = 0x10,   /* 设备 -> 上位机，建议 20~50Hz */
    PROTO_MSG_TARGET    = 0x20,   /* 上位机 -> 设备，建议 20Hz */
    PROTO_MSG_MODE      = 0x21,   /* 上位机 -> 设备，事件触发 */
    PROTO_MSG_ESTOP     = 0x22,   /* 上位机 -> 设备，事件触发 */
    PROTO_MSG_HEARTBEAT = 0x23,   /* 双向，1Hz */
    PROTO_MSG_VERSION   = 0x24,   /* 双向，连接时一次 */
    PROTO_MSG_SENSOR    = 0x30,   /* 设备 -> 上位机，调试页用（扩展帧） */
    PROTO_MSG_PULSE     = 0x31,   /* 上位机 -> 设备，直接给某路脉宽（扩展帧） */
    PROTO_MSG_CALIB     = 0x33    /* 双向，零偏校准（扩展帧） */
} ProtoMsgId;

typedef struct {
    uint8_t type;
    uint8_t len;
    uint8_t payload[PROTO_MAX_PAYLOAD];
} ProtoFrame;

/* ==========================================================================
 * 多链路解析器实例
 * ==========================================================================
 * 原来解析状态是文件级 static，全工程只有一个。接上 A2 控制盒之后，
 * USB（上位机）与 USART2（控制盒）会同时有字节进来，共用一个状态机必然互相踩、
 * 解析全乱。所以把状态收进 ProtoCtx，一条链路一个实例：
 *
 *   ProtoCtx s_ctx_usb;    // 上位机走 USB
 *   ProtoCtx s_ctx_uart;   // 控制盒走 USART2
 *
 * 两路各自独立同步、独立校验，解析出的帧最后交给同一个 App_HandleFrame()，
 * 上层完全感觉不到差别——这正是任务书 4.2"传输层与协议分离"的延伸。
 */

/* 接收帧队列深度：满了丢最旧的一帧 */
#define PROTO_QUEUE_LEN   8U

typedef struct {
    /* ---- 解析状态机 ---- */
    uint8_t state;                                      /* 取值见 protocol.c 的 RxState */
    uint8_t type;                                       /* 本帧类型 */
    uint8_t len;                                        /* 本帧载荷长度 */
    uint8_t idx;                                        /* 载荷已收几个字节 */
    uint8_t payload[PROTO_MAX_PAYLOAD];                 /* 载荷暂存 */
    uint8_t crc_buf[PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD];

    /* ---- 解析出的完整帧队列（环形） ---- */
    ProtoFrame queue[PROTO_QUEUE_LEN];
    uint8_t q_head;                                     /* 写指针 */
    uint8_t q_tail;                                     /* 读指针 */
    uint8_t q_count;                                    /* 队列中帧数 */
} ProtoCtx;

/* ---- 解析：喂字节、取帧 ---- */
void Proto_Init(ProtoCtx *ctx);
void Proto_FeedByte(ProtoCtx *ctx, uint8_t byte);      /* 传输层每收到一个字节就调一次 */
bool Proto_PopFrame(ProtoCtx *ctx, ProtoFrame *frame); /* 主循环取一帧，非阻塞 */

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

/**
 * @brief 组 0x30 传感器原始数据帧（调试页用，扩展帧）
 * @param buf    输出缓冲区
 * @param values 8 个 int16，顺序：ax ay az（mg）、gx gy gz（0.1°/s）、temp（0.1°C）、pitch（0.1°）
 * @return 整帧长度（20）
 */
uint8_t Proto_BuildSensor(uint8_t *buf, const int16_t values[8]);

/**
 * @brief 组 0x33 零偏校准应答帧（扩展帧）
 * @param buf    输出缓冲区
 * @param status 0x00 进行中 / 0x01 完成 / 0x02 失败（本帧只有 1 字节载荷）
 * @return 整帧长度（5）
 */
uint8_t Proto_BuildCalib(uint8_t *buf, uint8_t status);

/**
 * @brief 0x31 调试脉宽命令（扩展帧）
 *
 * 载荷 4 字节：servo u8（0 底座 / 1 肩 / 2 肘 / 3 夹爪）、
 *              pulse u16（500~2500 µs，小端）、flags u8（bit0 输出使能）。
 * 这条通道绕过"角度 → 脉宽"的标定，直接把指定脉宽写到对应 PWM 通道，
 * 用于上位机调试页单路推动舵机找机械限位。
 */
typedef struct {
    uint8_t  servo;
    uint16_t pulse_us;
    uint8_t  flags;
} ProtoPulseCmd;

bool Proto_DecodePulse(const ProtoFrame *frame, ProtoPulseCmd *out);
uint8_t Proto_BuildPulse(uint8_t *buf, const ProtoPulseCmd *cmd);

#endif /* PROTOCOL_H */
