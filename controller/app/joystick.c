/**
 * @file    joystick.c
 * @brief   摇杆采样与滤波：中值滤波 → 一阶低通 → 死区 → 归一化
 *
 * 采样链路：
 *   ADC1 连续转换 + DMA 循环，把 4 个通道的结果一直刷新到 adc_dma_buf[0..3]，
 *   CPU 不参与搬运。本模块每 5 ms（200 Hz）读一次最新值。
 *
 * 通道对应（CubeMX 里 Rank 1~4 → PA0~PA3）：
 *   [0] 左摇杆 X    [1] 左摇杆 Y    [2] 右摇杆 X    [3] 右摇杆 Y
 */
#include "joystick.h"

#include "ctrl_config.h"

#include "stm32f1xx_hal.h"

#include <stddef.h>

/* ADC DMA 目标缓冲区（由 app 层定义并启动 DMA，这里只读） */
static const volatile uint16_t *s_adc;

/* 每个轴保留最近 CTRL_MEDIAN_LEN 个原始样本做中值 */
static uint16_t s_raw[CTRL_JOY_NUM][CTRL_MEDIAN_LEN];
static uint8_t  s_raw_idx[CTRL_JOY_NUM];

/* 低通滤波器的状态 */
static float s_filt[CTRL_JOY_NUM];

/* 各轴实测中点（上电标定得到） */
static float s_center[CTRL_JOY_NUM];

/* 中位标定的采样次数与间隔：16 次 × 1 ms，取平均 */
#define CTRL_CENTER_SAMPLES   16U
#define CTRL_CENTER_DELAY_MS  1U

/**
 * @brief 取最近的 CTRL_MEDIAN_LEN 个样本的中位数
 * @param axis 轴号
 * @return 中值
 *
 * 5 个元素用插入排序足够快（200 Hz × 4 轴 = 每秒 800 次，开销可忽略）。
 */
static uint16_t Joy_Median(uint8_t axis)
{
    uint16_t tmp[CTRL_MEDIAN_LEN];
    uint8_t i;
    uint8_t j;

    for (i = 0U; i < CTRL_MEDIAN_LEN; i++) {
        tmp[i] = s_raw[axis][i];
    }

    /* 插入排序 */
    for (i = 1U; i < CTRL_MEDIAN_LEN; i++) {
        uint16_t key = tmp[i];
        j = i;
        while ((j > 0U) && (tmp[j - 1U] > key)) {
            tmp[j] = tmp[j - 1U];
            j--;
        }
        tmp[j] = key;
    }

    return tmp[CTRL_MEDIAN_LEN / 2U];
}

void Joy_Init(const volatile uint16_t *adc_dma_buf)
{
    uint8_t axis;
    uint8_t i;

    s_adc = adc_dma_buf;

    for (axis = 0U; axis < CTRL_JOY_NUM; axis++) {
        s_raw_idx[axis] = 0U;
        /* 低通初值取中点数，避免上电后从 0 慢慢爬上来（那样会误触发运动） */
        s_filt[axis]    = (float)CTRL_ADC_CENTER;
        /* 标定前先用标称中点兜底 */
        s_center[axis]  = (float)CTRL_ADC_CENTER;
        for (i = 0U; i < CTRL_MEDIAN_LEN; i++) {
            s_raw[axis][i] = (uint16_t)CTRL_ADC_CENTER;
        }
    }
}

void Joy_CalibrateCenter(void)
{
    uint8_t axis;
    uint8_t n;

    if (s_adc == NULL) {
        return;
    }

    for (axis = 0U; axis < CTRL_JOY_NUM; axis++) {
        uint32_t sum = 0U;

        for (n = 0U; n < CTRL_CENTER_SAMPLES; n++) {
            sum += s_adc[axis];
            HAL_Delay(CTRL_CENTER_DELAY_MS);
        }
        s_center[axis] = (float)sum / (float)CTRL_CENTER_SAMPLES;

        /* 标定完把滤波器也拉到中位，避免第一次采样就把"偏移"当成推杆 */
        s_filt[axis] = s_center[axis];
    }
}

void Joy_Update(void)
{
    uint8_t axis;

    if (s_adc == NULL) {
        return;
    }

    for (axis = 0U; axis < CTRL_JOY_NUM; axis++) {
        /* 1. 把最新一次 DMA 结果压入窗口 */
        s_raw[axis][s_raw_idx[axis]] = s_adc[axis];
        s_raw_idx[axis] = (uint8_t)((s_raw_idx[axis] + 1U) % CTRL_MEDIAN_LEN);

        /* 2. 中值滤波：去掉偶发尖峰 */
        float median = (float)Joy_Median(axis);

        /* 3. 一阶低通：y += α(x − y) */
        s_filt[axis] += CTRL_FILTER_ALPHA * (median - s_filt[axis]);
    }
}

float Joy_GetAxis(uint8_t axis)
{
    float delta;
    float span;

    if (axis >= CTRL_JOY_NUM) {
        return 0.0f;
    }

    delta = s_filt[axis] - s_center[axis];

    /* 死区：回中附近直接当 0，避免机械臂蠕动 */
    if ((delta < (float)CTRL_ADC_DEADBAND) && (delta > -(float)CTRL_ADC_DEADBAND)) {
        return 0.0f;
    }

    /* 过了死区之后从 0 连续增长（先减去死区再归一化），避免死区边缘跳变 */
    span = s_center[axis] - (float)CTRL_ADC_DEADBAND;
    if (delta > 0.0f) {
        return (delta - (float)CTRL_ADC_DEADBAND) / span;
    }
    return (delta + (float)CTRL_ADC_DEADBAND) / span;
}
