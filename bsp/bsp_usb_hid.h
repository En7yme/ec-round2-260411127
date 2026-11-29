#ifndef BSP_USB_HID_H
#define BSP_USB_HID_H

#include <stdbool.h>
#include <stdint.h>

#define USB_HID_REPORT_SIZE     64U
#define USB_HID_RX_RING_SIZE    256U

void UsbHid_Init(void);

/* 只在 USB 中断回调（CUSTOM_HID_OutEvent_FS）里调用 */
void UsbHid_RxPush(uint8_t byte);

/* 主循环调用，取一个字节 */
bool UsbHid_RxPop(uint8_t *byte);

/* 发一帧：内部补零到 64 字节并调用 USBD_CUSTOM_HID_SendReport。
 * 端点忙时直接返回 false（丢弃本帧），绝不等待——不能阻塞 200Hz 控制节拍。 */
bool UsbHid_Send(const uint8_t *frame, uint16_t len);

#endif /* BSP_USB_HID_H */
