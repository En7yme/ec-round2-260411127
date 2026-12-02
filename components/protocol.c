/**
 * @file    protocol.c
 * @brief   协议帧编解码：CRC8、组帧、流式解析、载荷编解码
 *
 * ==========================================================================
 * 这个文件的定位
 * ==========================================================================
 * 纯软件逻辑，既不认识 USB，也不认识机械臂：
 *   输入：一串字节（来自 CDC 还是 Custom HID，由调用方决定）
 *   输出：完整帧（ProtoFrame），交给 application 层处理
 *
 * 正因为如此，换传输链路时这个文件一行都不用改（任务书 4.2 的要求）。
 *
 * ==========================================================================
 * 接收方向的数据流
 * ==========================================================================
 *   传输层收到字节
 *        │  Proto_FeedByte()      逐字节推进状态机，边收边判
 *        │  [CRC 校验通过]
 *        │  Queue_Push()          完整帧入队
 *        ▼
 *   Proto_PopFrame()              应用层在 while 循环里取
 *        ▼
 *   App_HandleFrame()             按帧类型分发（0x20/0x21/0x22/…）
 *
 * 为什么要队列：解析在"收字节"时发生，处理在"取帧"时发生。中间隔一个队列，
 * 就能保证不会在解析到一半的时候去改机械臂状态，也避免一帧没处理完又来一帧。
 *
 * ==========================================================================
 * 发送方向
 * ==========================================================================
 *   Proto_BuildStatus() / Proto_BuildVersion() / Proto_BuildHeartbeat()
 *        → 组好一整帧
 *        → 由应用层通过 UsbTransport->send() 交给传输层
 *
 * ==========================================================================
 * 帧格式（任务书附件一）
 * ==========================================================================
 *   偏移  0     1      2        3 .. 3+N        3+N
 *   字段  A5    type   len      payload         crc8
 *
 *   - len 是"载荷字节数"，不含帧头/类型/len/CRC；
 *   - 多字节字段一律小端；
 *   - CRC 覆盖第 0 字节到第 3+N-1 字节。
 *
 * ==========================================================================
 * 建议阅读顺序
 * ==========================================================================
 *   1. Proto_FeedByte()   —— 状态机，全文最核心的一段
 *   2. Proto_BuildFrame() —— 组帧，和解析互为逆过程
 *   3. Proto_BuildStatus()—— 状态帧的字段排布
 *   4. 其余都是它的辅助函数
 */
#include "protocol.h"

#include <string.h>

/* ==========================================================================
 * 接收帧队列
 * ==========================================================================
 * 解析（Proto_FeedByte）在收字节时完成，处理（App_HandleFrame）在主循环里进行。
 * 队列把两者解耦：一次最多缓存 8 帧，满了就丢最旧的一帧。
 * 8 帧的容量足够吸收"上位机 20Hz 连发 + 主循环偶尔被 USB 中断拖住"的抖动。
 */
#define PROTO_QUEUE_LEN   8U

/* 解析状态机的五个状态，对应帧结构的五个部分 */
typedef enum {
    RX_WAIT_SOF = 0,    /* 等帧头 0xA5 */
    RX_WAIT_TYPE,       /* 等帧类型 */
    RX_WAIT_LEN,        /* 等载荷长度 */
    RX_WAIT_PAYLOAD,    /* 收载荷，收满 len 个 */
    RX_WAIT_CRC         /* 收 CRC 并与自己算的比对 */
} RxState;

/* ---- 解析器的运行状态 ---- */
static RxState s_state;                              /* 当前处于哪个状态 */
static uint8_t s_type;                               /* 本帧的类型 */
static uint8_t s_len;                                /* 本帧的载荷长度 */
static uint8_t s_idx;                                /* 载荷已收几个字节 */
static uint8_t s_payload[PROTO_MAX_PAYLOAD];         /* 载荷暂存 */
static uint8_t s_crc_buf[PROTO_HEADER_LEN + PROTO_MAX_PAYLOAD]; /* 帧头起到载荷止，供 CRC 用 */

/* ---- 帧队列（环形） ---- */
static ProtoFrame s_queue[PROTO_QUEUE_LEN];
static uint8_t s_q_head;    /* 写指针：Queue_Push 用 */
static uint8_t s_q_tail;    /* 读指针：Proto_PopFrame 用 */
static uint8_t s_q_count;   /* 当前队列里有几帧 */

/**
 * @brief 把 int16 按小端写进缓冲区
 * @param p 目标缓冲区（至少 2 字节）
 * @param v 待写入的值
 *
 * 协议规定多字节字段小端：低字节在前。手写位运算而不是 memcpy，
 * 是因为这样不依赖主机字节序，换编译器/换平台行为都一致。
 */
static void PutS16(uint8_t *p, int16_t v)
{
    p[0] = (uint8_t)((uint16_t)v & 0xFFU);
    p[1] = (uint8_t)(((uint16_t)v >> 8) & 0xFFU);
}

/**
 * @brief 从缓冲区按小端读出一个 int16
 * @param p 源缓冲区（至少 2 字节）
 * @return 拼好的有符号 16 位值
 *
 * 是 PutS16 的反函数。先拼成 uint16 再强转 int16，
 * 让编译器按补码解释负数（例如 0xFF 0xFF -> -1）。
 */
static int16_t GetS16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/**
 * @brief 解析出的完整帧入队
 * @param frame 已经过 CRC 校验的帧
 *
 * 队满时的策略是"丢最旧的一帧"，而不是丢新的。
 * 原因：新帧更可能是急停、模式切换这类必须立即生效的指令，
 * 丢新帧等于把最紧急的命令吞掉。
 */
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

/**
 * @brief 计算 CRC8
 * @param data 数据首地址
 * @param len  字节数
 * @return 8 位校验值
 *
 * 参数与任务书第 7 节一致：多项式 0x07、初值 0x00、不反射、输出不做异或。
 * 算法是最朴素的逐位法：
 *   每进来一个字节先异或到 crc，然后左移 8 次，
 *   每次若最高位是 1（说明移出去的是 1），就异或多项式 0x07。
 */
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

/**
 * @brief 复位解析状态机与接收队列
 *
 * 上电初始化时调用一次。注意它只清"协议层自己的状态"，
 * 不动传输层的环形缓冲——那些属于 bsp 层的事。
 */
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
 * @brief 逐字节解析：整个协议层的核心状态机
 * @param byte 传输层送进来的一个字节
 *
 * 每来一个字节，按当前状态决定它属于帧的哪一部分，然后推进状态。
 * 五个状态一一对应帧的五个部分，收满 CRC 并校验通过才算解析出一帧。
 *
 * 两个关键容错：
 *  1. 长度非法（> 32）立即回到找帧头，避免被一个错误的 len 拖住整条流；
 *  2. CRC 不对就丢弃整帧、不回复、也不重置超时计时器（任务书第 6 节的规定）。
 *
 * 为什么载荷里出现 0xA5 也不会误判：因为长度是已知的，
 * 进入 RX_WAIT_PAYLOAD 后只按计数收字节，不再看内容。
 *
 * 另一个兼容分支（RX_WAIT_SOF 里的 else if）：
 * 实测上位机 ArmHost V1.1 在 Custom HID 下会把帧头 0xA5 当成 HID 报告 ID 消费掉，
 * 设备端收到的报文从"类型字节"开始。这里遇到合法的类型字节时就补一个虚拟帧头，
 * 靠 CRC 兜底——假帧过不了校验，对正常发送 0xA5 的链路也没有影响。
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
            s_state = RX_WAIT_CRC;          /* 没有载荷，直接等 CRC */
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
        /* 无论校验成功还是失败，都要回到找帧头，准备下一帧 */
        s_state = RX_WAIT_SOF;
        break;

    default:
        s_state = RX_WAIT_SOF;
        break;
    }
}

/**
 * @brief 从接收队列取一帧
 * @param frame 输出参数，取到的帧会拷到这里
 * @return true = 取到一帧；false = 队列空
 *
 * 非阻塞设计：应用层放在 while 循环里，一次把队列排空，
 * 循环体里没有等待，所以不会拖慢 200Hz 的插补节拍。
 */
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

/**
 * @brief 组一帧：帧头 + 类型 + 长度 + 载荷 + CRC
 * @param buf     输出缓冲区，容量至少 3 + len + 1
 * @param type    帧类型
 * @param payload 载荷首地址，可为 NULL（此时 len 必须为 0）
 * @param len     载荷字节数
 * @return 整帧长度（含帧头与 CRC）
 *
 * 三个组帧函数（状态/版本/心跳）都调用它，保证帧格式只有一处实现。
 */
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
    /* CRC 覆盖帧头到载荷末尾，共 3 + len 个字节 */
    buf[PROTO_HEADER_LEN + len] = Proto_Crc8(buf, (uint16_t)(PROTO_HEADER_LEN + len));

    return (uint16_t)(PROTO_HEADER_LEN + len + 1U);
}

/**
 * @brief 解析 0x20 目标角度帧
 * @param frame       收到的帧
 * @param q01deg      输出：四轴目标角（0.1°），顺序为底座/肩/肘/夹爪
 * @param duration_ms 输出：期望运动时间，0 表示按最大速度
 * @param profile     输出：曲线类型 0 阶跃 / 1 梯形 / 2 S 曲线
 * @return false 表示类型或长度不对，调用方应当忽略该帧
 *
 * 载荷 11 字节：4×int16 角度（偏移 0~7）+ uint16 duration（8~9）+ uint8 profile（10）。
 * 先校验类型和长度再取字段，避免拿脏数据去驱动机械臂。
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
 * @param buf          输出缓冲区
 * @param act          四轴实际角度（0.1°）
 * @param tgt          四轴目标角度（0.1°）
 * @param pitch_01deg  末端实测俯仰角；没有传感器时填 0（任务书允许）
 * @param status       状态位（自动/回零/故障/运动/传感器失效/超时）
 * @return 整帧长度（23）
 *
 * 载荷布局严格按任务书附件一 4.1：
 *   偏移 0~7    q1..q4 实际角
 *   偏移 8~15   q1..q4 目标角
 *   偏移 16     pitch
 *   偏移 18     status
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

/**
 * @brief 组 0x24 版本应答帧
 * @param buf 输出缓冲区
 * @return 整帧长度（6）
 *
 * 设备侧固定回 major=0x01、minor=0x00（任务书 4.6）。
 * 上位机连接成功后发一次查询，用它确认固件与协议版本一致。
 * 结果帧应为：A5 24 02 01 00 4B。
 */
uint8_t Proto_BuildVersion(uint8_t *buf)
{
    uint8_t payload[PROTO_VERSION_PAYLOAD_LEN] = { 0x01U, 0x00U };

    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_VERSION,
                                     payload, (uint8_t)PROTO_VERSION_PAYLOAD_LEN);
}

/**
 * @brief 组 0x23 心跳应答帧
 * @param buf 输出缓冲区
 * @param seq 收到的心跳序号，原样带回
 * @return 整帧长度（5）
 *
 * 协议规定"收到后原样回发"：序号不是自己生成的，是抄对方发来的那一个。
 * 上位机靠这个判断链路是否存活。
 */
uint8_t Proto_BuildHeartbeat(uint8_t *buf, uint8_t seq)
{
    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_HEARTBEAT, &seq, 1U);
}

/**
 * @brief 组 0x30 传感器原始数据帧（调试页用，扩展帧）
 * @param buf    输出缓冲区
 * @param values 8 个 int16，顺序：ax ay az（mg）、gx gy gz（0.1°/s）、
 *               temp（0.1°C）、pitch（0.1°）
 * @return 整帧长度（3 + 16 + 1 = 20）
 *
 * 标准协议 0x10 只带一个 pitch，调试时看不到三轴原始值，无法判断
 * "传感器轴向对不对、零偏有多大"。这个扩展帧就是为标定准备的：
 * 上位机的 MPU6050 页面直接显示这 8 个数。
 * 它不参与验收判分，正常演示时可以不发。
 */
uint8_t Proto_BuildSensor(uint8_t *buf, const int16_t values[8])
{
    uint8_t payload[PROTO_SENSOR_PAYLOAD_LEN];

    for (uint8_t i = 0U; i < 8U; i++) {
        PutS16(&payload[i * 2U], values[i]);
    }

    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_SENSOR,
                                     payload, (uint8_t)PROTO_SENSOR_PAYLOAD_LEN);
}

/**
 * @brief 组 0x33 零偏校准应答帧（扩展帧）
 * @param buf    输出缓冲区
 * @param status 0x00 进行中 / 0x01 完成 / 0x02 失败
 * @return 整帧长度（5）
 *
 * 上位机"零偏校准"按钮发 0x33 载荷 0x01，设备开始采样并先回 0x00，
 * 采样结束后再回 0x01；若此时机械臂在动，直接回 0x02 表示失败——
 * 运动中的角速度不是零偏，强行校准会把运动量扣进去。
 */
uint8_t Proto_BuildCalib(uint8_t *buf, uint8_t status)
{
    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_CALIB, &status, 1U);
}

/**
 * @brief 解析 0x31 调试脉宽命令（扩展帧）
 * @param frame 收到的帧
 * @param out   解析结果
 * @return false = 类型或长度不对
 */
bool Proto_DecodePulse(const ProtoFrame *frame, ProtoPulseCmd *out)
{
    if ((frame->type != (uint8_t)PROTO_MSG_PULSE) ||
        (frame->len != PROTO_PULSE_PAYLOAD_LEN) ||
        (out == NULL)) {
        return false;
    }

    out->servo    = frame->payload[0];
    out->pulse_us = (uint16_t)((uint16_t)frame->payload[1] |
                               ((uint16_t)frame->payload[2] << 8));
    out->flags    = frame->payload[3];

    return true;
}

/**
 * @brief 组 0x31 应答（原样回显，上位机据此确认已执行）
 * @return 整帧长度（8）
 */
uint8_t Proto_BuildPulse(uint8_t *buf, const ProtoPulseCmd *cmd)
{
    uint8_t payload[PROTO_PULSE_PAYLOAD_LEN];

    if (cmd == NULL) {
        return 0U;
    }

    payload[0] = cmd->servo;
    PutS16(&payload[1], (int16_t)cmd->pulse_us);
    payload[3] = cmd->flags;

    return (uint8_t)Proto_BuildFrame(buf, (uint8_t)PROTO_MSG_PULSE,
                                     payload, (uint8_t)PROTO_PULSE_PAYLOAD_LEN);
}
