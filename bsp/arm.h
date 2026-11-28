#ifndef ARM_H
#define ARM_H
#include "main.h"
#include <stdint.h>


void Arm_Init(void);

//统一接收四个轴的目标角度，内部自动计算时间并同步插补
void Arm_SetTarget(int16_t q2_base, int16_t q1_shoulder, int16_t q2_elbow, int16_t q3_gripper);

// 放在 5ms 定时器里插补和PWM输出
void Arm_Update(void);

// 获取当前的实际角度（给上位机上报用）
void Arm_GetActPos(int16_t *q0, int16_t *q1, int16_t *q2, int16_t *q3);

// 获取目标角度（给上位机上报用）
void Arm_GetTgtPos(int16_t *q0, int16_t *q1, int16_t *q2, int16_t *q3);




#endif