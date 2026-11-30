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

static uint8_t s_rx_storage[USB_CDC_RX_RING_SIZE];
static RingBuf s_rx_ring;

/* 发送缓冲必须是静态的：CDC_Transmit_FS 只保存指针、真正发送是异步的，
 * 而调用方（App_ReportStatus）传进来的是栈上数组，函数一返回就失效了。
 * 这里先拷进静态缓冲，USB 发完之前那块内存一直有效。 */
static uint8_t s_tx_buf[USB_CDC_TX_BUF_SIZE];

void UsbCdc_Init(void)
{
    RingBuf_Init(&s_rx_ring, s_rx_storage, USB_CDC_RX_RING_SIZE);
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
 * @brief 发送一帧
 * @note  先查上一包是否发完（TxState），忙就直接丢弃，绝不阻塞 50Hz 上报节拍。
 *        帧在 CDC 上是字节流，长度就是帧长，不做补零。
 */
bool UsbCdc_Send(const uint8_t *frame, uint16_t len)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if ((frame == NULL) || (hcdc == NULL) || (hcdc->TxState != 0U)) {
        return false;
    }
    if (len > USB_CDC_TX_BUF_SIZE) {
        len = USB_CDC_TX_BUF_SIZE;
    }

    (void)memcpy(s_tx_buf, frame, len);
    return (CDC_Transmit_FS(s_tx_buf, len) == (uint8_t)USBD_OK);
}

const UsbTransport usb_transport_cdc = {
    "cdc",
    UsbCdc_Init,
    UsbCdc_RxPop,
    UsbCdc_Send
};

#endif /* USB_LINK_CDC == 1 */
