#ifndef PROTOCOL_H
#define PROTOCOL_H

#define MAX_SPEED_OFFSET 50.0f
#include <stdint.h>

// 计算 CRC8 (多项式 0x07)
uint8_t CRC8_Calc(uint8_t *data, uint16_t len);

// 打包 0x10 状态上报帧 (总长 23 字节)
void Protocol_PackStatus(uint8_t *buffer, 
    int16_t q1_act, int16_t q2_act, int16_t q3_act, int16_t q4_act,
    int16_t q1_tar, int16_t q2_tar, int16_t q3_tar, int16_t q4_tar,
    int16_t pitch, uint8_t status);

// 解析从 USB 收到的数据（放在主循环里，非阻塞）
void Protocol_ParseRx(void);

#endif