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
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
#define KEY2_Pin GPIO_PIN_2
#define KEY2_GPIO_Port GPIOE
#define KEY3_Pin GPIO_PIN_3
#define KEY3_GPIO_Port GPIOE
#define KEY4_Pin GPIO_PIN_4
#define KEY4_GPIO_Port GPIOE
#define GuangdianPA1_Pin GPIO_PIN_1
#define GuangdianPA1_GPIO_Port GPIOA
#define Guangdian_Pin GPIO_PIN_2
#define Guangdian_GPIO_Port GPIOA
#define GuangdianPE9_Pin GPIO_PIN_9
#define GuangdianPE9_GPIO_Port GPIOE
#define GuangdianPE11_Pin GPIO_PIN_11
#define GuangdianPE11_GPIO_Port GPIOE
#define RELAY_ZHILUN_Pin GPIO_PIN_13
#define RELAY_ZHILUN_GPIO_Port GPIOE
#define GuangdianPB11_Pin GPIO_PIN_11
#define GuangdianPB11_GPIO_Port GPIOB
#define siganPD14_Pin GPIO_PIN_14
#define siganPD14_GPIO_Port GPIOD
#define siganPD15_Pin GPIO_PIN_15
#define siganPD15_GPIO_Port GPIOD
#define siganPC8_Pin GPIO_PIN_8
#define siganPC8_GPIO_Port GPIOC
#define siganPC9_Pin GPIO_PIN_9
#define siganPC9_GPIO_Port GPIOC
#define GuangdianA15_Pin GPIO_PIN_15
#define GuangdianA15_GPIO_Port GPIOA
#define KYE1_Pin GPIO_PIN_1
#define KYE1_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
