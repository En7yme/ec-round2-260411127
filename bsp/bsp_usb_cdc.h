#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include <stdint.h>

/* USB 中断里调用（usbd_cdc_if.c 的 CDC_Receive_FS）：
 * 把收到的字节逐个塞进环形缓冲，主循环再喂给协议解析器。
 * 中断里只做搬运，不做任何解析。 */
void UsbCdc_RxPush(uint8_t byte);

#endif /* BSP_USB_CDC_H */
