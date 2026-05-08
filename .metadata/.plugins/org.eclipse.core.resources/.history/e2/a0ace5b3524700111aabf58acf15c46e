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
#define PI   3.14159265f
#define SYS_CLK_FREQ_50MHZ   0
#define SYS_CLK_FREQ_80MHZ   1
#define SYS_CLK_FREQ_100MHZ  2

#define SERVO_MAX_TICKS 2500
#define SERVO_MIN_TICKS 500

#define DIR_PIN   GPIO_PIN_12
#define DIR_PORT  GPIOB
#define STEP_PIN  GPIO_PIN_13
#define STEP_PORT GPIOB

#define L1          250.0f
#define L2          450.0f
#define POST_OFFSET 80.0f

#define STATE_IDLE          0
#define STATE_MOVING_ARM    1
#define STATE_WAITING_SEG   2
#define STATE_MOVING_WRIST  3

#define CUTTER_OPEN     0
#define CUTTER_CLOSED   1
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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
