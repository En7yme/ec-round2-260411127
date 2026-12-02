#ifndef ARM_H
#define ARM_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * 关节编号：下标与协议帧 0x10 / 0x20 的字段顺序一一对应
 * ==========================================================================
 * 千万别小看这个顺序。协议里 q1 是底座、q2 是肩、q3 是肘、q4 是夹爪，
 * 如果这里数组顺序和协议不一致，就会出现"上位机让肩动、实际肘在动"这种灵异现象。
 * 所以下面用枚举显式写死下标，任何地方都不要再写 0/1/2/3 这种裸数字。
 */
typedef enum {
    ARM_JOINT_BASE = 0,   /* 底座   TIM4_CH1 / PB6 */
    ARM_JOINT_SHOULDER,   /* 肩     TIM4_CH2 / PB7 */
    ARM_JOINT_ELBOW,      /* 肘     TIM4_CH3 / PB8 */
    ARM_JOINT_GRIPPER,    /* 夹爪   TIM4_CH4 / PB9 */
    ARM_JOINT_COUNT       /* 数量哨兵，永远排在最后 */
} ArmJoint;

/* ==========================================================================
 * 插补曲线类型：取值必须和协议 0x20 帧的 profile 字段一致
 * ==========================================================================
 * 协议规定：0 = 阶跃，1 = 梯形，2 = S 曲线。
 * 这里刻意让枚举值等于协议值，上位机直接传过来就能用，不需要转换表。
 */
typedef enum {
    ARM_PROFILE_STEP = 0,       /* 阶跃：不做速度规划，立刻到位（调试用，会甩关节） */
    ARM_PROFILE_TRAPEZOID = 1,  /* 梯形速度：加速 - 匀速 - 减速 */
    ARM_PROFILE_SCURVE = 2      /* S 曲线：加速度也连续，最柔和 */
} ArmProfile;

/* 角度单位：0.1°，与协议一致。900 表示 90.0° */
#define ARM_UPDATE_PERIOD_MS   5U    /* 插补周期 5ms = 200Hz（任务书 T2 要求不低于 200Hz） */

/* ==========================================================================
 * 对外接口
 * ========================================================================== */

/* 上电初始化：启动四路 PWM 并输出零位 */
void Arm_Init(void);

/* 插补一步。必须由上层每 5ms 调用一次，不能放在中断里跑（里面有浮点除法和 4 次寄存器写） */
void Arm_Update(void);

/**
 * @brief 下发四个轴的目标角度
 * @param q01deg      目标角度数组，单位 0.1°，顺序按 ArmJoint
 * @param duration_ms 期望运动时间(ms)；填 0 表示按标定表的最大速度自动估算
 * @param profile     插补曲线，见 ArmProfile
 *
 * @note 越界的目标会被软限位钳位后再执行，不会输出超行程的脉宽（任务书 T3）。
 *       当前版本不返回"哪个轴被钳了"，因为状态帧里没有对应的状态位；
 *       等确定要把钳位事件上报到哪一位时，在这里加一个查询接口即可。
 */
void Arm_SetTarget(const int16_t q01deg[ARM_JOINT_COUNT], uint16_t duration_ms, uint8_t profile);

/* 立即停止。位置舵机保持当前位置；连续旋转底座会立刻回 1500us 停转 */
void Arm_Hold(void);

/* 读当前角度（开环估算值，用于状态上报） */
void Arm_GetActPos(int16_t q01deg[ARM_JOINT_COUNT]);

/* 读目标角度（已钳位，用于状态上报） */
void Arm_GetTgtPos(int16_t q01deg[ARM_JOINT_COUNT]);

/* 是否正在运动（用于状态帧 bit3） */
bool Arm_IsMoving(void);

/**
 * @brief 调试用：把某一路舵机直接推到指定脉宽（配合 0x31 扩展帧）
 * @param joint    关节编号：0 底座 / 1 肩 / 2 肘 / 3 夹爪
 * @param pulse_us 目标脉宽，µs（按任务书 T1 的 500~2500 钳位）
 *
 * 绕过"角度 → 脉宽"的标定映射，直接写 CCR，用于上位机调试页找机械限位，
 * 也是 T1"脉宽可调范围覆盖 500~2500µs"的验证通道。
 */
void Arm_SetPulseDebug(uint8_t joint, uint16_t pulse_us);

#endif /* ARM_H */
