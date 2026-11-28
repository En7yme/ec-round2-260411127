/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "arm.h"
#include "stdlib.h"
#include "bsp_usb_hid.h"
#include "protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint8_t tx_heartbeat_flag = 0;
volatile uint8_t tx_heartbeat_seq = 0;
uint16_t heartbeat_timeout_cnt = 0; // 超时计数器
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
volatile uint8_t f_1ms=0;//1ms的控制节拍
volatile uint16_t tick=0;//计时器
uint8_t key_state=1;//用于反转led的按键的状态 1=高电平 未按下

//声明四个状态变量
void State_auto();//自动模式
void State_manual();//手动模式
void State_return();//回零模式
void State_fault();//故障模式

//定义状态机结构体
typedef struct{        
  void (*f)(void);
} StateMachine;


//状态机数组
StateMachine state_tab[4]={
  {State_auto},
  {State_manual},
  {State_return},
  {State_fault}
};
Sys_State current_sys_state=STATE_MANUAL;//定义当前系统状态 
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */

  Arm_Init();
  Arm_SetTarget(0, 450, 450, 0);
  HAL_TIM_Base_Start_IT(&htim3);//开启时基
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    
    Protocol_ParseRx();
    // 心跳后台重试发送
    if (tx_heartbeat_flag) {
        uint8_t tx_hb[64] = {0};
        tx_hb[0] = 0xA5;
        tx_hb[1] = 0x23;
        tx_hb[2] = 1; 
        tx_hb[3] = tx_heartbeat_seq;
        tx_hb[4] = CRC8_Calc(tx_hb, 4);
        
        // 只有发送成功才清除标志位
        if (USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, tx_hb, 64) == USBD_OK) {
            tx_heartbeat_flag = 0; 
        }
    }

    if(f_1ms){
      tick++;
      f_1ms=0;
      // 【后台任务】解析上位机指令

      if(tick%1000==0){//LED以1Hz闪烁
      //   HAL_GPIO_TogglePin(CHECK_GPIO_Port, CHECK_Pin);
        heartbeat_timeout_cnt++;
        if (heartbeat_timeout_cnt >= 3) {
            // 连续 3 秒没收到心跳，进入安全态
            current_sys_state = STATE_FAULT;
            // status_bit 的 bit5（指令超时）置 1
        }
      }
      //每1ms要执行的-------------------

      

      //-------------------------------
      
      //200Hz插补周期-------------------
      if(tick%5==0){
        Arm_Update();

      } 
      //----------------------------------------------

      //50Hz状态上报--------------------
      if(tick%20==0){

        // 根据状态机设置状态位
        uint8_t status_bit = 0x00; //手动为0
        if (current_sys_state == STATE_AUTO) status_bit |= 0x01;
        if (current_sys_state == STATE_FAULT) status_bit |= 0x04;

        int16_t q0_a, q1_a, q2_a, q3_a;
        int16_t q0_t, q1_t, q2_t, q3_t;
        
        // 直接从 arm.c 拿数据
        Arm_GetActPos(&q0_a, &q1_a, &q2_a, &q3_a);
        Arm_GetTgtPos(&q0_t, &q1_t, &q2_t, &q3_t);

        //数据发送
        uint8_t tx_buffer[30];
        Protocol_PackStatus(tx_buffer, 
          q0_a, q1_a, q2_a, q3_a,
          q0_t, q1_t, q2_t, q3_t,
          0, status_bit);
        
        USB_SendData(tx_buffer, 23);

        //按键翻转LED
        uint8_t current_key=HAL_GPIO_ReadPin(USERKEY_GPIO_Port, USERKEY_Pin);
        if(current_key==GPIO_PIN_RESET && key_state==GPIO_PIN_SET){//下降沿
          HAL_GPIO_TogglePin(CHECK_GPIO_Port, CHECK_Pin);
        }
        key_state=current_key;
        //------------------------------

      }
      
    
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){//1ms节拍中断
  if(htim==&htim3){
    f_1ms=1;//把1ms标志位置1
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
