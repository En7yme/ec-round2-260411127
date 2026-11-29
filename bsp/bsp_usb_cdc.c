#include "bsp_usb.h"

/* CDC 版本要先在 CubeMX 里把 USB_DEVICE 的类改成 Communication Device Class (CDC)，
 * 重新生成代码后，usbd_cdc_if.c 里会提供 CDC_Transmit_FS / CDC_Receive_FS。
 *
 * 启用步骤：
 *  1. CubeMX 里 USB_DEVICE -> Class for FS IP 选择 Communication Device Class (CDC)；
 *  2. 生成代码（会新增 USB_DEVICE/App/usbd_cdc_if.c 并替换 usbd_custom_hid_if.c）；
 *  3. 在 usbd_cdc_if.c 的 CDC_Receive_FS 里加一行 UsbCdc_RxPush(Buf[i]);
 *  4. CMakeLists.txt 里把 USB_LINK_CDC 改成 1。
 * 之后 protocol.c / application/ 完全不用改。 */
#if (USB_LINK_CDC == 1)

#include "ringbuf.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"

#include <string.h>

#define USB_CDC_RX_RING_SIZE   512U

static uint8_t s_rx_storage[USB_CDC_RX_RING_SIZE];
static RingBuf s_rx_ring;

void UsbCdc_RxPush(uint8_t byte);
void UsbCdc_Init(void);
bool UsbCdc_RxPop(uint8_t *byte);
bool UsbCdc_Send(const uint8_t *frame, uint16_t len);

void UsbCdc_Init(void)
{
    RingBuf_Init(&s_rx_ring, s_rx_storage, USB_CDC_RX_RING_SIZE);
}

/* 由 usbd_cdc_if.c 的 CDC_Receive_FS 调用 */
void UsbCdc_RxPush(uint8_t byte)
{
    (void)RingBuf_Push(&s_rx_ring, byte);
}

bool UsbCdc_RxPop(uint8_t *byte)
{
    return RingBuf_Pop(&s_rx_ring, byte);
}

bool UsbCdc_Send(const uint8_t *frame, uint16_t len)
{
    if (frame == NULL) {
        return false;
    }
    return (CDC_Transmit_FS((uint8_t *)frame, len) == (uint8_t)USBD_OK);
}

const UsbTransport usb_transport_cdc = {
    "cdc",
    UsbCdc_Init,
    UsbCdc_RxPop,
    UsbCdc_Send
};

#endif /* USB_LINK_CDC == 1 */
