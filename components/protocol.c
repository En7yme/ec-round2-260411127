#include "protocol.h"
#include "bsp_usb_hid.h"
#include "arm.h"
#include "main.h"
#include <stdint.h>

// 1. CRC8 算法（任务书附件一原版代码）
uint8_t CRC8_Calc(uint8_t *data, uint16_t len) {
    uint8_t crc = 0x00;
    while (len--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++) {
            if (crc & 0x80) crc = (crc << 1) ^ 0x07;
            else crc <<= 1;
        }
    }
    return crc;
}

// 2. 打包状态上报帧 0x10 (载荷 19 字节，总长 23 字节)
void Protocol_PackStatus(uint8_t *buffer, 
    int16_t q1_act, int16_t q2_act, int16_t q3_act, int16_t q4_act,
    int16_t q1_tar, int16_t q2_tar, int16_t q3_tar, int16_t q4_tar,
    int16_t pitch, uint8_t status)
    {
    buffer[0] = 0xA5;       // 帧头
    buffer[1] = 0x10;       // 帧类型
    buffer[2] = 19;         // 载荷长度
    
    //小端序手动拼接字节
    buffer[3] = q1_act & 0xFF; buffer[4] = (q1_act >> 8) & 0xFF;
    buffer[5] = q2_act & 0xFF; buffer[6] = (q2_act >> 8) & 0xFF;
    buffer[7] = q3_act & 0xFF; buffer[8] = (q3_act >> 8) & 0xFF;
    buffer[9] = q4_act & 0xFF; buffer[10] = (q4_act >> 8) & 0xFF;
    
    buffer[11] = q1_tar & 0xFF; buffer[12] = (q1_tar >> 8) & 0xFF;
    buffer[13] = q2_tar & 0xFF; buffer[14] = (q2_tar >> 8) & 0xFF;
    buffer[15] = q3_tar & 0xFF; buffer[16] = (q3_tar >> 8) & 0xFF;
    buffer[17] = q4_tar & 0xFF; buffer[18] = (q4_tar >> 8) & 0xFF;
    
    buffer[19] = pitch & 0xFF; buffer[20] = (pitch >> 8) & 0xFF;
    buffer[21] = status;
    
    // 计算 CRC (从第 0 字节算到第 21 字节)
    buffer[22] = CRC8_Calc(buffer, 22);
}

// 3. 接收状态机（核心：非阻塞切包）
void Protocol_ParseRx(void) {
    uint8_t byte;
    static uint8_t rx_state = 0; // 0=找帧头, 1=读类型, 2=读长度, 3=读载荷, 4=读CRC
    static uint8_t frame_type;
    static uint8_t payload_len;
    static uint8_t payload[64];
    static uint8_t payload_idx = 0;
    static uint8_t rx_buf_for_crc[70]; // 用于算 CRC
    
    while (USB_PopRxData(&byte)) {
        switch (rx_state) {
            case 0: // 找帧头
                if (byte == 0xA5) {
                    HAL_GPIO_TogglePin(CHECK_GPIO_Port, CHECK_Pin);//debug
                    rx_buf_for_crc[0] = byte;
                    rx_state = 1;
                }
                break;
            case 1: // 读类型
                frame_type = byte;
                rx_buf_for_crc[1] = byte;
                rx_state = 2;
                break;
            case 2: // 读长度
                payload_len = byte;
                rx_buf_for_crc[2] = byte;
                payload_idx = 0;
                if (payload_len > 32) rx_state = 0; // 非法长度直接重置
                else if (payload_len == 0) rx_state = 4; // 无载荷
                else rx_state = 3;
                break;
            case 3: // 读载荷
                payload[payload_idx] = byte;
                rx_buf_for_crc[3 + payload_idx] = byte;
                payload_idx++;
                if (payload_idx >= payload_len) rx_state = 4;
                break;
            case 4: // 读 CRC
            {
                uint8_t calc_crc = CRC8_Calc(rx_buf_for_crc, 3 + payload_len);
                if (calc_crc == byte) {
                    // HAL_GPIO_TogglePin(CHECK_GPIO_Port, CHECK_Pin);//debug
                    // CRC 校验通过，处理指令
                    extern Sys_State current_sys_state;
                    
                    if (frame_type == 0x20) { // 目标角度
                        // 手动拼装字节
                        int16_t q0 = payload[0] | (payload[1] << 8);
                        int16_t q1 = payload[2] | (payload[3] << 8);
                        int16_t q2 = payload[4] | (payload[5] << 8);
                        int16_t q3 = payload[6] | (payload[7] << 8);

                        current_sys_state = STATE_AUTO;

                        // 传入角度
                        Arm_SetTarget(q0,q1,q2,q3); 
                    }
                    else if (frame_type == 0x21) { // 模式切换
                        current_sys_state = (Sys_State)payload[0];
                    }
                    else if (frame_type == 0x22) { // 急停
                        current_sys_state = STATE_FAULT;
                    }
                    else if (frame_type == 0x23) { // 心跳
                        extern volatile uint8_t tx_heartbeat_flag;
                        extern volatile uint8_t tx_heartbeat_seq;
                        tx_heartbeat_seq = payload[0]; 
                        tx_heartbeat_flag = 1; // 通知主循环去发
                        heartbeat_timeout_cnt = 0; //  收到心跳，清零超时计时器
                    }
                    else if (frame_type == 0x24) { // 版本查询
                        uint8_t tx_buf[64] = {0};
                        tx_buf[0] = 0xA5;
                        tx_buf[1] = 0x24;
                        tx_buf[2] = 2;
                        tx_buf[3] = 0x01; // major
                        tx_buf[4] = 0x00; // minor
                        tx_buf[5] = CRC8_Calc(tx_buf, 5); 
                        USB_SendData(tx_buf, 6); 
}
                }
                rx_state = 0; // 解析完毕，重置状态等下一个帧头
            }
            break;
        }
    }
}