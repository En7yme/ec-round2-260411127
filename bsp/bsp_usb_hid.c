#include "bsp_usb_hid.h"
#include "usbd_customhid.h"

// 声明外部 USB 句柄
extern USBD_HandleTypeDef hUsbDeviceFS;

// 定义环形缓冲区大小 (256字节足够容纳几帧)
#define RX_BUF_SIZE 256
static uint8_t rx_buffer[RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

void USB_Init(void) {
    // 预留，暂时为空
}

// 中断回调里调用：把收到的字节塞进环形队列
void USB_PushRxData(uint8_t data) {
    uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
    // 如果队列没满，就塞入
    if (next != rx_tail) {
        rx_buffer[rx_head] = data;
        rx_head = next;
    }
}

// 协议解析层调用：从队列取字节
uint8_t USB_PopRxData(uint8_t *data) {
    if (rx_head == rx_tail) return 0; // 队列为空
    *data = rx_buffer[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return 1;
}

// 协议层发送数据：自动补零到 64 字节，且非阻塞
void USB_SendData(uint8_t *data, uint16_t len) {
    static uint8_t report[64] = {0}; // 默认全为 0
    // 每次清零，防止残留数据
    for (int i = 0; i < 64; i++) report[i] = 0; 

    if (len > 64) len = 64; // 防止越界
    
    // 把有效数据拷到报告里
    for (int i = 0; i < len; i++) {
        report[i] = data[i];
    }
    
    // 直接发！如果 BUSY 就直接丢弃，主循环绝不等待！
    USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, report, 64);
}