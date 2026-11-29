#include "bsp_usb.h"

#if (USB_LINK_CDC == 0)

#include "bsp_usb_hid.h"
#include "ringbuf.h"

#include "usb_device.h"
#include "usbd_customhid.h"

#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t s_rx_storage[USB_HID_RX_RING_SIZE];
static RingBuf s_rx_ring;

/* 发送缓冲：必须静态，USB 是异步发送，函数返回时数据还没发完 */
static uint8_t s_tx_report[USB_HID_REPORT_SIZE];

void UsbHid_Init(void)
{
    RingBuf_Init(&s_rx_ring, s_rx_storage, USB_HID_RX_RING_SIZE);
}

void UsbHid_RxPush(uint8_t byte)
{
    (void)RingBuf_Push(&s_rx_ring, byte);
}

bool UsbHid_RxPop(uint8_t *byte)
{
    return RingBuf_Pop(&s_rx_ring, byte);
}

bool UsbHid_Send(const uint8_t *frame, uint16_t len)
{
    if (frame == NULL) {
        return false;
    }
    if (len > USB_HID_REPORT_SIZE) {
        len = USB_HID_REPORT_SIZE;
    }

    /* 一次传输只放一帧，其余补 0（任务书第 5 节）。 */
    (void)memset(s_tx_report, 0, sizeof(s_tx_report));
    (void)memcpy(s_tx_report, frame, len);

    return (USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, s_tx_report,
                                       USB_HID_REPORT_SIZE) == (uint8_t)USBD_OK);
}

const UsbTransport usb_transport_hid = {
    "custom-hid",
    UsbHid_Init,
    UsbHid_RxPop,
    UsbHid_Send
};

#endif /* USB_LINK_CDC == 0 */
