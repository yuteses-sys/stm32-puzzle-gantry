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
#define MOTOR_DIR1_Pin GPIO_PIN_0
#define MOTOR_DIR1_GPIO_Port GPIOC
#define MOTOR_DIR2_Pin GPIO_PIN_1
#define MOTOR_DIR2_GPIO_Port GPIOC
#define MOTOR_DIR3_Pin GPIO_PIN_2
#define MOTOR_DIR3_GPIO_Port GPIOC
#define MOTOR_DIR4_Pin GPIO_PIN_3
#define MOTOR_DIR4_GPIO_Port GPIOC
#define Return_ZeroY_Pin GPIO_PIN_2
#define Return_ZeroY_GPIO_Port GPIOA
#define Return_ZeroX_Pin GPIO_PIN_3
#define Return_ZeroX_GPIO_Port GPIOA
#define LED_Pin GPIO_PIN_8
#define LED_GPIO_Port GPIOE
#define I2C2_SCL_Pin GPIO_PIN_10
#define I2C2_SCL_GPIO_Port GPIOB
#define I2C2_SDA_Pin GPIO_PIN_11
#define I2C2_SDA_GPIO_Port GPIOB
#define Severo_Pin GPIO_PIN_14
#define Severo_GPIO_Port GPIOB
#define Magnet_Pin GPIO_PIN_15
#define Magnet_GPIO_Port GPIOB
#define OLED_DC_Pin GPIO_PIN_11
#define OLED_DC_GPIO_Port GPIOD
#define OLED_RST_Pin GPIO_PIN_12
#define OLED_RST_GPIO_Port GPIOD
#define OLED_SDA_Pin GPIO_PIN_13
#define OLED_SDA_GPIO_Port GPIOD
#define OLED_SCL_Pin GPIO_PIN_14
#define OLED_SCL_GPIO_Port GPIOD
#define STEP_MOTOR1_Pin GPIO_PIN_6
#define STEP_MOTOR1_GPIO_Port GPIOC
#define STEP_MOTOR2_Pin GPIO_PIN_7
#define STEP_MOTOR2_GPIO_Port GPIOC
#define STEP_MOTOR3_Pin GPIO_PIN_8
#define STEP_MOTOR3_GPIO_Port GPIOC
#define STEP_MOTOR4_Pin GPIO_PIN_9
#define STEP_MOTOR4_GPIO_Port GPIOC
#define Buzzer_Pin GPIO_PIN_8
#define Buzzer_GPIO_Port GPIOA
#define K230_TX_Pin GPIO_PIN_12
#define K230_TX_GPIO_Port GPIOC
#define K230_RX_Pin GPIO_PIN_2
#define K230_RX_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
