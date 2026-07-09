/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/*
 * 电位器真实端点标定版 2026-07-07
 * 通道约定：CH0=右前，CH1=左后，CH2=左前，CH3=右后。
 * 实测确认：向下扇动时 ADC 变大，所以 LOW 是最上端，HIGH 是最下端。
 */
#define CH0_TARGET_LOW     900  // 右前：实测最上ADC
#define CH0_TARGET_HIGH   3000  // 右前：实测最下ADC
#define CH1_TARGET_LOW     900  // 左后：实测最上ADC
#define CH1_TARGET_HIGH   3300  // 左后：实测最下ADC
#define CH2_TARGET_LOW     900  // 左前：实测最上ADC
#define CH2_TARGET_HIGH   3300  // 左前：实测最下ADC
#define CH3_TARGET_LOW     900  // 右后：实测最上ADC
#define CH3_TARGET_HIGH   3300  // 右后：实测最下ADC

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define PWM_M2_1_Pin GPIO_PIN_2
#define PWM_M2_1_GPIO_Port GPIOA
#define PWM_M2_2_Pin GPIO_PIN_3
#define PWM_M2_2_GPIO_Port GPIOA
#define PWM_M4_1_Pin GPIO_PIN_0
#define PWM_M4_1_GPIO_Port GPIOB
#define PWM_M4_2_Pin GPIO_PIN_1
#define PWM_M4_2_GPIO_Port GPIOB
#define PWM_M1_1_Pin GPIO_PIN_15
#define PWM_M1_1_GPIO_Port GPIOA
#define PWM_M1_2_Pin GPIO_PIN_3
#define PWM_M1_2_GPIO_Port GPIOB
#define PWM_M3_1_Pin GPIO_PIN_4
#define PWM_M3_1_GPIO_Port GPIOB
#define PWM_M3_2_Pin GPIO_PIN_5
#define PWM_M3_2_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
