#ifndef BSP_USB_HID_H
#define BSP_USB_HID_H

#include <stdint.h>

// 初始化（如果需要的话）
void USB_Init(void);

// 主循环中调用，从缓冲区取出一个字节
uint8_t USB_PopRxData(uint8_t *data);

// 提供给 HID 中断回调调用，塞入一个字节
void USB_PushRxData(uint8_t data);

// 发送数据（自动补齐 64 字节）
void USB_SendData(uint8_t *data, uint16_t len);

#endif