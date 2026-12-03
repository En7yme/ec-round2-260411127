#ifndef CTRL_CONFIG_H
#define CTRL_CONFIG_H

/**
 * @file  ctrl_config.h
 * @brief 控制盒（A2）的全部可调参数，改参数只改这一个文件
 *
 * 单位约定与机械臂侧完全一致：角度 0.1°、角速度 0.1°/s、时间 ms。
 * 坐标也与上位机一致（底座 −180°~+180°，肩/肘 0°~180°，夹爪 0°~90°），
 * 控制盒直接发上位机坐标，机械臂内部自己做 0~180 ↔ −90~+90 的平移。
 */

/* ---------------- 摇杆采样 ---------------- */
#define CTRL_JOY_NUM            4U      /* 两个摇杆 × 两轴 */
#define CTRL_ADC_CENTER         2048    /* 12 位 ADC 中点 */
#define CTRL_ADC_DEADBAND       150     /* 死区，LSB；防止回中时机械臂蠕动 */
#define CTRL_MEDIAN_LEN         5U      /* 中值滤波窗口（奇数） */
#define CTRL_FILTER_ALPHA       0.20f   /* 一阶低通系数 α，越小越平滑但越迟钝 */

/* ---------------- 任务周期 ---------------- */
#define CTRL_CTRL_PERIOD_MS     5U      /* 200 Hz：采样 + 速度规划 + 位置积分 */
#define CTRL_SEND_PERIOD_MS     50U     /* 20 Hz：发 0x20 目标角度 */
#define CTRL_BEAT_PERIOD_MS     1000U   /* 1 Hz：发 0x23 心跳 */

/* 发 0x20 时给的预计运动时间。
 * 20 Hz 更新目标，给 60 ms 让机械臂的插补一直在"追"当前目标，
 * 既不顿挫也不会因为 duration 太短而频繁重启。 */
#define CTRL_TARGET_DURATION_MS 60U
#define CTRL_PROFILE            2U      /* 0 阶跃 / 1 梯形 / 2 S 曲线 */

/* ---------------- 按键 ---------------- */
#define CTRL_KEY_DEBOUNCE_MS    20U     /* 消抖时间 */
#define CTRL_LONG_PRESS_MS      1000U   /* 长按判定 */

/* ---------------- 四轴的运动参数 ---------------- */
/* 每轴：行程（0.1°）/ 满速（0.1°/s）/ 加速度（0.1°/s²）
 * 底座行程最大给快一些；夹爪行程短但要跟手。 */
#define CTRL_Q1_MIN            (-1800)
#define CTRL_Q1_MAX             1800
#define CTRL_Q1_VMAX            450.0f
#define CTRL_Q1_ACC            1500.0f

#define CTRL_Q2_MIN             0
#define CTRL_Q2_MAX             1800
#define CTRL_Q2_VMAX            300.0f
#define CTRL_Q2_ACC            1000.0f

#define CTRL_Q3_MIN             0
#define CTRL_Q3_MAX             1800
#define CTRL_Q3_VMAX            300.0f
#define CTRL_Q3_ACC            1000.0f

#define CTRL_Q4_MIN             0
#define CTRL_Q4_MAX             900
#define CTRL_Q4_VMAX            450.0f
#define CTRL_Q4_ACC            1500.0f

/* 上电时的初始目标（与机械臂上电回零的姿态一致） */
#define CTRL_Q1_INIT            0
#define CTRL_Q2_INIT            900     /* 肩 90°：上臂竖直 */
#define CTRL_Q3_INIT            900     /* 肘 90°：前臂与上臂共线 */
#define CTRL_Q4_INIT            0

/* ---------------- 串口 ---------------- */
/* 控制盒 USART1 → 机械臂 USART2，115200 8N1，只需 TX/RX/GND 三根线 */
#define CTRL_LINK_BAUD          115200U

#endif /* CTRL_CONFIG_H */
