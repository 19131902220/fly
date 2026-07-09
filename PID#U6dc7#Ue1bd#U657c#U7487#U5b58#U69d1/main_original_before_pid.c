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
#include "elrs.h"
#include "speed.h"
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
extern ADC_HandleTypeDef hadc1;
volatile uint16_t adc_buf[4];


// 全局状态标志
volatile uint8_t  dir[4] = {0, 0, 0, 0};               // 初始方向全为正转
volatile uint8_t dir_changed[4];     // 换向完成标志，防止重复换向
volatile uint8_t all_in_position[4];
volatile uint8_t prev_zone[4];
volatile uint8_t  global_target_zone = 0;               // 0=全体向低区走, 1=全体向高区走
volatile uint16_t threshold_low[4]  = {CH0_TARGET_LOW ,CH1_TARGET_LOW , CH2_TARGET_LOW  , CH3_TARGET_LOW };
volatile uint16_t threshold_high[4] = {CH0_TARGET_HIGH , CH1_TARGET_HIGH , CH2_TARGET_HIGH  , CH3_TARGET_HIGH };
#define PWM_BASE   3000   // 正常速度 PWM，可根据电机调节
#define PWM_BOOST  3000   // 加速 PWM，需小于定时器 ARR
uint8_t any_motor_stopped = 0; // 是否有电机已到达
uint16_t pwm_now[4] = {0,0,0,0};
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
//        // 清除可能残留的复位标志
//        __HAL_RCC_CLEAR_RESET_FLAGS();
//        // 请求系统复位
//        __disable_irq();
//        __DSB();
//        SCB->AIRCR = (0x5FA << SCB_AIRCR_VECTKEY_Pos)
//                     | SCB_AIRCR_SYSRESETREQ_Msk;
//        __DSB();
//        __ISB();
//        while(1);   // 等待复位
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
  HAL_Delay (3000);
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
  ELRS_Init();
  ELRS_Knob_Switch_Init();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  

  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1)
	{
		volatile int16_t offset = channels.value_0; // 根据灵敏度调整系数
		if (elrs_data.Switch == 1)
			{
				if (elrs_data.Mode == 2)
					{
						uint8_t all_stopped_in_zone = 1;
						any_motor_stopped = 0;   // 每次循环重新检测
					
						/* ----- 1. 决定每个电机方向，并检查是否有已停电机 ----- */
						for (int i = 0; i < 2; i++)
						{
							volatile int32_t adjusted_low = threshold_low[i] + offset;
							volatile int32_t adjusted_high = threshold_high[i] + offset;
							if (global_target_zone == 0)   // 目标低区
							{
								if (adc_buf[i] <= adjusted_low)
								{
									dir[i] = 2;                     // 停止
									any_motor_stopped = 1;          // 标记有电机已到达
								}
								else
								{
									dir[i] = 1;                     // 正转
									all_stopped_in_zone = 0;
								}
							}
							else                           // 目标高区
							{
								if (adc_buf[i] >= adjusted_high)
								{
									dir[i] = 2;                     // 停止
									any_motor_stopped = 1;
								}
								else
								{
									dir[i] = 0;                     // 反转
									all_stopped_in_zone = 0;
								}
							}
						}
						for (int i = 2; i < 4; i++)
						{
							volatile int32_t adjusted_low1 = threshold_low[i] - offset;
							volatile int32_t adjusted_high1 = threshold_high[i] - offset;
							if (global_target_zone == 1)   // 目标低区
							{
								if (adc_buf[i] <= adjusted_low1)
								{
									dir[i] = 2;                     // 停止
									any_motor_stopped = 1;          // 标记有电机已到达
								}
								else
								{
									dir[i] = 1;                     // 正转
									all_stopped_in_zone = 0;
								}
							}
							else                           // 目标高区
							{
								if (adc_buf[i] >= adjusted_high1)
								{
									dir[i] = 2;                     // 停止
									any_motor_stopped = 1;
								}
								else
								{
									dir[i] = 0;                     // 反转
									all_stopped_in_zone = 0;
								}
							}
						}

						/* ----- 2. 全体停稳则换向 ----- */
						if (all_stopped_in_zone)
						{
							global_target_zone = !global_target_zone;
						}

						/* ----- 3. 动态计算每个电机的实际 PWM ----- */
						for (int i = 0; i < 4; i++)
						{
							if (dir[i] == 2)
							{
								pwm_now[i] = 0;                     // 停止的电机 PWM=0
							}
							else
							{
								// 如果已经有其他电机停了，本电机加速
								pwm_now[i] = (any_motor_stopped) ? PWM_BOOST : PWM_BASE;
							}
						}
					}
				else if(elrs_data.Mode == 1)
					{
				// ======== 电位器位置跟随模式 ========
						uint16_t targe[4] = {2048,2048,2048,2048};  // 电位器 ADC 值作为目标（需确保 adc_buf[4] 已配置）
						uint8_t DEAD_ZONE =50;
						for (int i = 0; i < 4; i++)
						{
							if (adc_buf[i] < targe[i] - DEAD_ZONE)         // 当前位置低于目标，正转增加
							{
								dir[i] = 0;
							}
							else if (adc_buf[i] > targe[i] + DEAD_ZONE)    // 当前位置高于目标，反转减小
							{
								dir[i] = 1;
							}
							else                                          // 在死区内，停止
							{
								dir[i] = 2;
							}
						}
						// 所有运动电机使用统一速度（可自行替换为动态加速）
						for (int i = 0; i < 4; i++)
						pwm_now[i] = (dir[i] == 2) ? 0 : 1500;
					}
				else
					{
						// ======== 电位器位置跟随模式 ========
						uint16_t target[4] = {1024,1024,3072,3072};  // 电位器 ADC 值作为目标（需确保 adc_buf[4] 已配置）
						uint8_t DEAD_ZONE =50;
						for (int i = 0; i < 4; i++)
						{
							if (adc_buf[i] < target[i] - DEAD_ZONE)         // 当前位置低于目标，正转增加
							{
								dir[i] = 0;
							}
							else if (adc_buf[i] > target[i] + DEAD_ZONE)    // 当前位置高于目标，反转减小
							{
								dir[i] = 1;
							}
							else                                          // 在死区内，停止
							{
								dir[i] = 2;
							}
						}
						// 所有运动电机使用统一速度（可自行替换为动态加速）
						for (int i = 0; i < 4; i++)
						pwm_now[i] = (dir[i] == 2) ? 0 : 1500;
					}
							// 电机0
				if (dir[0] == 0)
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_now[0]);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
				}
				else if (dir[0] == 1)
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_now[0]);
				}
				else
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
				}

				// 电机1
				if (dir[1] == 0)
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, pwm_now[1]);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
				}
				else if (dir[1] == 1)
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, pwm_now[1]);
				}
				else
				{
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
					__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
				}

				// 电机2
				if (dir[2] == 0)
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pwm_now[2]);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
				}
				else if (dir[2] == 1)
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pwm_now[2]);
				}
				else
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
				}

				// 电机3
				if (dir[3] == 0)
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pwm_now[3]);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
				}
				else if (dir[3] == 1)
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pwm_now[3]);
				}
				else
				{
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
					__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
				}
			}
		else
			{
				/* 开关关闭：全部停止 */
				__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
				__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
				__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
				__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_4, 0);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, 0);
				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, 0);
			}
			/* ----- 4. 输出 PWM ----- */
		
		HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, 4);
	}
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)  //���ڽ����жϻص�����
{
	if(huart == &huart1)   //�жϴ���1�ж�	
	{
		ELRS_UARTE_RxCallback(Size);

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
