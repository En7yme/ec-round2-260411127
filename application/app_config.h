#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/**
 * @file  app_config.h
 * @brief 应用层可调参数集中在这里，答辩时改参数不用满工程找魔数
 *
 * 外设开关 APP_HAS_USART / APP_HAS_IMU 对应还没在 CubeMX 里生成的外设：
 * 现在都是 0，代码保持可编译；在 CubeMX 里配好并重新生成后改成 1 即可。
 */

/* ---- 节拍 ---- */
#define APP_CTRL_PERIOD_MS        5U     /* 200Hz 插补（任务书 T2 要求不低于 200Hz） */
#define APP_REPORT_PERIOD_MS      20U    /* 50Hz 状态上报（任务书 4.1 建议 20~50Hz） */

/* ---- 超时（任务书第 6 节）---- */
#define APP_CMD_TIMEOUT_MS        3000U  /* 3 秒没收到 0x20：保持姿态 + bit5 */
#define APP_HEARTBEAT_TIMEOUT_MS  3000U  /* 3 秒没收到心跳：保持姿态 + bit5 */
#define APP_IMU_TIMEOUT_MS        1000U  /* I2C 连续 1 秒失败：进故障态 + bit4/bit2 */

/* ---- 按键 / LED ---- */
#define APP_KEY_DEBOUNCE_MS       20U
#define APP_LED_BLINK_MS          500U   /* 正常 1Hz 闪烁（任务书 T0） */
#define APP_LED_FAULT_BLINK_MS    100U   /* 故障态 5Hz 快闪，远远一看就知道出事了 */

/* ---- 外设开关 ---- */
#define APP_HAS_USART             1      /* USART2 开机自检打印（T0），CubeMX 已配 PA2/PA3 */

/* 开机自检打印用的工程名（任务书 T0 要求打印工程名） */
#define APP_PROJECT_NAME          "Quad_axis_roboticArm"
#define APP_HAS_IMU               1      /* MPU6050 姿态检测（T4），CubeMX 已配 I2C2 */

#endif /* APP_CONFIG_H */
