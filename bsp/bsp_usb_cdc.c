#include "bsp_usb.h"

/* CDC 传输层实现。
 * 前提：CubeMX 里 USB_DEVICE 的类已改为 Communication Device Class (CDC)，
 *       由 usbd_cdc_if.c 提供 CDC_Transmit_FS / CDC_Receive_FS。
 * 与 HID 版本的差异只有两点：
 *   1. 发送是字节流，不需要补零到 64 字节；
 *   2. 接收回调一次可能给多个字节，逐个塞进环形缓冲即可。
 * 协议层（components/protocol.c）和应用层完全不需要知道这些。
 */
#if (USB_LINK_CDC == 1)

#include "bsp_usb_cdc.h"
#include "ringbuf.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <string.h>

/* USB 设备句柄定义在 usb_device.c 里 */
extern USBD_HandleTypeDef hUsbDeviceFS;

#define USB_CDC_RX_RING_SIZE   512U
#define USB_CDC_TX_BUF_SIZE     64U   /* 单帧最长 36 字节，留余量 */
#define USB_CDC_TX_QUEUE_LEN     4U   /* 发送队列深度：吸收偶发的连续上报 */

static uint8_t s_rx_storage[USB_CDC_RX_RING_SIZE];
static RingBuf s_rx_ring;

/* 发送队列。为什么需要：
 * CDC_Transmit_FS 是异步的，它只保存指针；调用方（App_ReportStatus）传的是
 * 栈上数组，函数返回就失效，所以必须拷进静态内存。
 *
 * 单缓冲的问题：上一包没发完时新帧无处可放。任务书 T5a 要求"发送缓冲满时
 * 丢弃最旧数据，不得阻塞控制节拍"，所以这里做成 4 深的环形队列，
 * 满时覆盖最旧的一帧。 */
static uint8_t  s_tx_slot[USB_CDC_TX_QUEUE_LEN][USB_CDC_TX_BUF_SIZE];
static uint16_t s_tx_len[USB_CDC_TX_QUEUE_LEN];
static uint8_t  s_tx_head;      /* 写指针 */
static uint8_t  s_tx_tail;      /* 读指针 */
static uint8_t  s_tx_count;     /* queue 中待发帧数 */

/* 正在发送的那一帧要独占一块内存，避免被队列覆盖 */
static uint8_t  s_tx_inflight[USB_CDC_TX_BUF_SIZE];

/**
 * @brief 若 USB 空闲且有排队帧，启动下一帧发送
 * @note  TxState != 0 表示上一包还没搬完，此时什么都不做。
 */
static void UsbCdc_Flush(void)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if ((hcdc == NULL) || (hcdc->TxState != 0U) || (s_tx_count == 0U)) {
        return;
    }

    (void)memcpy(s_tx_inflight, s_tx_slot[s_tx_tail], s_tx_len[s_tx_tail]);
    (void)CDC_Transmit_FS(s_tx_inflight, s_tx_len[s_tx_tail]);

    s_tx_tail = (uint8_t)((s_tx_tail + 1U) % USB_CDC_TX_QUEUE_LEN);
    s_tx_count--;
}

void UsbCdc_Init(void)
{
    RingBuf_Init(&s_rx_ring, s_rx_storage, USB_CDC_RX_RING_SIZE);

    s_tx_head  = 0U;
    s_tx_tail  = 0U;
    s_tx_count = 0U;
}

void UsbCdc_RxPush(uint8_t byte)
{
    (void)RingBuf_Push(&s_rx_ring, byte);
}

bool UsbCdc_RxPop(uint8_t *byte)
{
    return RingBuf_Pop(&s_rx_ring, byte);
}

/**
 * @brief 发送一帧（入队后立即尝试启动发送，绝不阻塞）
 * @note  队列满时丢弃最旧的一帧，保证最新的状态帧一定能进去（任务书 T5a）。
 *        帧在 CDC 上是字节流，长度就是帧长，不做补零。
 */
bool UsbCdc_Send(const uint8_t *frame, uint16_t len)
{
    if (frame == NULL) {
        return false;
    }
    if (len > USB_CDC_TX_BUF_SIZE) {
        len = USB_CDC_TX_BUF_SIZE;
    }

    UsbCdc_Flush();     /* 先把积压的尽量发出去 */

    if (s_tx_count >= USB_CDC_TX_QUEUE_LEN) {
        /* 队列满：丢掉最旧的一帧，给最新数据腾位置 */
        s_tx_tail = (uint8_t)((s_tx_tail + 1U) % USB_CDC_TX_QUEUE_LEN);
        s_tx_count--;
    }

    (void)memcpy(s_tx_slot[s_tx_head], frame, len);
    s_tx_len[s_tx_head] = len;
    s_tx_head = (uint8_t)((s_tx_head + 1U) % USB_CDC_TX_QUEUE_LEN);
    s_tx_count++;

    UsbCdc_Flush();
    return true;
}

const UsbTransport usb_transport_cdc = {
    "cdc",
    UsbCdc_Init,
    UsbCdc_RxPop,
    UsbCdc_Send
};

#endif /* USB_LINK_CDC == 1 */
