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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "foc_run.h"
#include "led.h"
#include "vofa.h"
#include "motor_driver.h"
#include "current_sense.h"
#include "encoder.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_ADC2_Init();
  MX_TIM3_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  /*硬件接口层初始化*/
  led_init_all();
  current_sense_init(&g_current,&hadc2);
  encoder_init(&g_kth7823, &htim3, ENCODER_CPR, MOTOR_POLE_PAIRS);
  motor_driver_init();
  foc_run_init();
  /*校准工作：先使能栅极驱动、输出零矢量，让偏置电路进入工作状态后再标电流零偏*/
  motor_driver_enable();
  HAL_Delay(100);
  current_sense_calibrate(&g_current);
  printf("CS offset U=%d W=%d (x10)\r\n", (int)(g_current.offset[0] * 10.0f), (int)(g_current.offset[1] * 10.0f));
  if (foc_align_rotor()) printf("Align OK\r\n");
  else                   printf("Align Failed\r\n");
  motor_driver_disable();
  HAL_Delay(200);
  /*启动FOC中断*/
 /*	printf("HPW_Foc Running\r\n");
  motor_driver_enable();
  g_foc.mode = FOC_MODE_SPEED;  
  g_foc.rpm_target = 500;
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);   // 清掉初始化时 UG 置起的 UIF 
  HAL_TIM_Base_Start_IT(&htim2); */
   /* ===== 齿槽标定 + 运行时查表前馈 ===== */
  foc_cogging_init();
  printf("HPW_Foc Running\r\n");
  motor_driver_enable();

  /* 位置模式锁住当前角度，再启动 TIM2，让位置/速度/电流三环接管 */
  g_foc.mode = FOC_MODE_POSITION;
  g_foc.rpm_target = 0.0f;
  g_foc.iq_target = 0.0f;
  g_foc.pos_target = encoder_get_mech_angle_total(&g_kth7823) * 180.0f / PI;
  __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);   /* 清掉初始化时 UG 置起的 UIF */
  HAL_TIM_Base_Start_IT(&htim2);
  HAL_Delay(300);

  printf("Cogging calibrating...\r\n");
  if (foc_cogging_calibrate())
  {
      printf("Cogging OK\r\n");
      foc_cogging_dump();          /* 720 点 CSV 从串口输出 */

      /* 第二步：切速度模式 100rpm，运行时按角度查表前馈
         每 3s 自动开关一次前馈，方便同一次 VOFA 记录里对比补偿前后 */
      g_foc.mode = FOC_MODE_SPEED;
      g_foc.iq_target = 0.0f;
      g_foc.rpm_target = 100.0f;
      foc_cogging_enable(1U);
      printf("Speed 100rpm, FF toggle 3s\r\n");
  }
  else
  {
      printf("Cogging Failed\r\n");
      g_foc.mode = FOC_MODE_STOP;
      g_foc.iq_target = 0.0f;
      g_foc.rpm_target = 0.0f;
      HAL_Delay(10);
      motor_driver_disable();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    {
      static uint32_t s_t_ff = 0U;
      static uint8_t  s_ff_on = 1U;

      if (g_foc.mode == FOC_MODE_SPEED)
      {
        if (s_t_ff == 0U)
        {
          s_t_ff = HAL_GetTick();
          if (s_t_ff == 0U) s_t_ff = 1U;
        }
        else if ((HAL_GetTick() - s_t_ff) >= 3000U)
        {
          s_t_ff = HAL_GetTick();
          s_ff_on = (s_ff_on != 0U) ? 0U : 1U;
          foc_cogging_enable(s_ff_on);
          printf("FF %s\r\n", s_ff_on ? "ON" : "OFF");
        }
      }
    }
    vofa_send_task();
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
