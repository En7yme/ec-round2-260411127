#include "arm.h"
#include "stm32f4xx_hal_tim.h"
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#define GRIPPER_PULSE_MIN 1200.0f //经实测夹爪舵机脉宽1200-->0度  1350-->90度
#define GRIPPER_PULSE_MAX 1350.0f
#define GRIPPER_ANG_MIN 0.0f
#define GRIPPER_ANG_MAX 900.0f

#define SERVO_TO_PULSE_MIN 500.0f
#define SERVO_TO_PULSE_MAX 2500.0f
#define SERVO_TO_PULSE_MID 1500.0f
#define SERVO_TO_PULSE_K 1.111f
#define SERVO_ANG_MIN -900.0f
#define SERVO_ANG_MAX 900.0f

#define MAX_BASE_SPEED_OFFSET 70.0f //底座的最大允许速度偏移（保护机械结构）
#define BASE_MAX_STEP_ANGLE 12.0f //设定全速下，每5ms转过的角度

extern TIM_HandleTypeDef htim4;

//----------内部变量定义----------------------------------------------------

typedef struct {//0号舵机 底座
    int16_t target_angle;
    int16_t current_angle; // 软件积分的开环角度（估算值）
} Base360_t;

Base360_t base360;

//1-3号舵机结构体
typedef struct {
    float start_pulse;
    float target_pulse;
    float current_pulse;
    float total_diff; //脉宽总差值

    uint8_t pwm_ch;//通道

    int16_t target_angle;  // 目标角度 (0.1度)  用于状态上报
    int16_t current_angle; // 当前角度 (0.1度)  用于状态上报
} Joint180_t;

Joint180_t arm180[3]; // 索引 0=肩(Ch2), 1=肘(Ch3), 2=夹爪(Ch4)

//---------------------------------------------------------------------------
//-------=全局插补控制变量------------------------

uint16_t total_steps=0;//总步数
uint16_t current_step=0;//当前走了几步
float base_speed_offset=0.0f; // 底座的基准速度偏移
float base_dir=1.0f;

//----------------------------------------------
//--------------映射函数-------------------------------------------------------------------------------

float shder_and_el_to_Servo(float angle){
    // 软限位钳位
    if(angle < SERVO_ANG_MIN) angle = SERVO_ANG_MIN;
    if(angle > SERVO_ANG_MAX) angle = SERVO_ANG_MAX;
    return (angle*SERVO_TO_PULSE_K + SERVO_TO_PULSE_MID);
}

// 连杆映射：夹爪开合(0~900) -> 舵机脉宽(1200~1350)
float Gripper_To_Servo(float gripper_angle) {
    // 软限位钳位
    if(gripper_angle < GRIPPER_ANG_MIN) gripper_angle = GRIPPER_ANG_MIN;
    if(gripper_angle > GRIPPER_ANG_MAX) gripper_angle = GRIPPER_ANG_MAX;
    
    return (gripper_angle/GRIPPER_ANG_MAX*(GRIPPER_PULSE_MAX-GRIPPER_PULSE_MIN) + GRIPPER_PULSE_MIN);
}

//--------------------------------------------------------------------------------------------------------
//------------------------对外接口 插补控制计算--------------------------------------------------


void Arm_Init(void) {
    //启动启动启动启动！
    HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_1);//底座
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);//肩
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);//肘
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);//夹爪
    
    // 初始化

    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1500); // 底座不动

    for(int i=0; i<2; i++) {//肩 肘
        if(i==0) arm180[i].pwm_ch = TIM_CHANNEL_2;
        else arm180[i].pwm_ch = TIM_CHANNEL_3;
        arm180[i].current_pulse = SERVO_TO_PULSE_MID;
        arm180[i].current_angle = 0;
    }
    
    // 夹爪 
    arm180[2].pwm_ch = TIM_CHANNEL_4;
    arm180[2].current_pulse = GRIPPER_PULSE_MIN;
    arm180[2].current_angle = 0;

    //底座
    base360.current_angle = 0;
    base360.target_angle = 0;
}



// 自动模式下发目标角度  软限位钳位之后就把角度映射成脉宽，便于armupdata()进行插补和速度规划
void Arm_SetTarget(int16_t q0_base, int16_t q1_shoulder, int16_t q2_elbow, int16_t q3_gripper) {
    
    //===========处理123号舵机 肩 肘 夹爪====================================
    int16_t targets[3] = {q1_shoulder, q2_elbow, q3_gripper};
    float max_diff_123 = 0.0f; // 记录 123 轴中最大的脉宽差
    
    for(int i=0; i<3; i++) {
        // 限位
        if(i==2) {
            if(targets[i] < GRIPPER_PULSE_MIN) targets[i] = GRIPPER_ANG_MIN;
            if(targets[i] > GRIPPER_ANG_MAX) targets[i] = GRIPPER_ANG_MAX;
        } else {
            if(targets[i] < SERVO_ANG_MIN) targets[i] = SERVO_ANG_MIN;
            if(targets[i] > SERVO_ANG_MAX) targets[i] = SERVO_ANG_MAX;
        }

        
        arm180[i].target_angle = targets[i];
        arm180[i].start_pulse = arm180[i].current_pulse;
        
        //软限位钳位之后就把角度映射成脉宽，便于armupdata()进行插补和速度规划
        if(i==2) arm180[i].target_pulse = Gripper_To_Servo(targets[i]);
        else     arm180[i].target_pulse = shder_and_el_to_Servo(targets[i]);
        
        arm180[i].total_diff = arm180[i].target_pulse - arm180[i].start_pulse;
        
        float diff = fabs(arm180[i].total_diff);
        if(diff > max_diff_123) max_diff_123 = diff;
    }

    // ================= 处理 0 号舵机 底座 =================
    base360.target_angle = q0_base;
    float base_diff = base360.target_angle - base360.current_angle; // 剩余要转的角度差
    
    if (fabs(base_diff) < 5.0f) { // 误差极小(0.5度)，不动
        base_dir = 0.0f;
        base_speed_offset = 0.0f;
    } else {
        base_dir = (base_diff > 0) ? 1.0f : -1.0f;
    }

    // ================= 动态规划总步数  =================
    // A. 123轴需要的步数 (按每步最大 2us 脉宽变化算)
    uint16_t steps_123 = (uint16_t)(max_diff_123 / 2.0f);
    
    // B. 底座需要的步数 (按底座全速允许的最大单步角度算)
    uint16_t steps_base = (uint16_t)(fabs(base_diff) / BASE_MAX_STEP_ANGLE);
    
    // C. 取两者的最大值作为总步数，确保无论谁走得更远，都有足够的时间走完
    total_steps = (steps_123 > steps_base) ? steps_123 : steps_base;
    if(total_steps < 20) total_steps = 20; // 保底至少走 100ms
    current_step = 0;

    // ================= 动态计算底座速度偏移 =================
    if (base_dir != 0.0f) {
        // 核心公式：为了在 total_steps 内走完 base_diff，需要的平均速度偏移量
        // 根据之前的假设：每步最大走 BASE_MAX_STEP_ANGLE 时，偏移为 MAX_BASE_SPEED_OFFSET
        // 并且 S 曲线中，速度因子 v_f 的平均值约为 1.0（最大值1.5）
        float raw_offset = (fabs(base_diff) * MAX_BASE_SPEED_OFFSET) / (BASE_MAX_STEP_ANGLE * (float)total_steps);
        
        // 安全限幅（绝对不能超过硬件限制）
        if (raw_offset > MAX_BASE_SPEED_OFFSET) {
            raw_offset = MAX_BASE_SPEED_OFFSET;
        }
        base_speed_offset = raw_offset;
    }
    
}

// 在 5ms 定时器中调用，执行插补与PWM输出
void Arm_Update(void) {
    if (current_step >= total_steps) return;

    // 计算统一的进度 p 和 S 曲线因子 f, v_f
    float p = (float)current_step / (float)total_steps;
    float f = (3.0f * p * p) - (2.0f * p * p * p);
    float v_f = 6.0f * p * (1.0f - p); // 速度因子 (0 -> 1.5 -> 0)

    // ================ 1. 更新底座 (360度) =====================
    if (base_dir != 0.0f) {
        // 当前时刻的速度偏移
        float offset = base_speed_offset * v_f * base_dir;
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, (uint16_t)(1500.0f + offset));
        
        // 开环积分：计算这段时间底座转了多少度
        // offset / MAX_BASE_SPEED_OFFSET 是当前速度占最大速度的比例
        // 乘以 BASE_MAX_STEP_ANGLE 就是当前这 5ms 转过的角度
        base360.current_angle += (offset / MAX_BASE_SPEED_OFFSET) * BASE_MAX_STEP_ANGLE;
    } else {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1500);
    }

    // ================== 2. 更新肩、肘、夹爪 (180度) ===============
    for(int i=0; i<3; i++) {
        arm180[i].current_pulse = arm180[i].start_pulse + (arm180[i].total_diff * f);
        
        // 同步更新当前角度 (反推)
        if(i==2) arm180[i].current_angle = (int16_t)((arm180[i].current_pulse - 1200.0f) / 150.0f * 900.0f);
        else     arm180[i].current_angle = (int16_t)((arm180[i].current_pulse - 1500.0f) / 1.111f);

        __HAL_TIM_SET_COMPARE(&htim4, arm180[i].pwm_ch, (uint16_t)(arm180[i].current_pulse + 0.5f));
    }

    current_step++;
    
    // 结束时强制刹停底座并修正角度误差
    if (current_step >= total_steps) {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 1500);
        // 强制对齐目标角度，消除浮点数累积误差
        base360.current_angle = base360.target_angle; 
    }
}

void Arm_GetActPos(int16_t *q0, int16_t *q1, int16_t *q2, int16_t *q3) {//外部获取上报所需的实际角度
    *q0 = (int16_t)base360.current_angle;
    *q1 = arm180[0].current_angle;
    *q2 = arm180[1].current_angle;
    *q3 = arm180[2].current_angle;
}

void Arm_GetTgtPos(int16_t *q0, int16_t *q1, int16_t *q2, int16_t *q3) {//外部获取上报所需的目标角度
    *q0 = base360.target_angle;
    *q1 = arm180[0].target_angle;
    *q2 = arm180[1].target_angle;
    *q3 = arm180[2].target_angle;
}