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
#define KEY_Pin GPIO_PIN_0
#define KEY_GPIO_Port GPIOC
#define Left_TX_Pin GPIO_PIN_0
#define Left_TX_GPIO_Port GPIOA
#define Left_RX_Pin GPIO_PIN_1
#define Left_RX_GPIO_Port GPIOA
#define IMU_TX_Pin GPIO_PIN_2
#define IMU_TX_GPIO_Port GPIOA
#define IMU_RX_Pin GPIO_PIN_3
#define IMU_RX_GPIO_Port GPIOA
#define Mode_Pin GPIO_PIN_4
#define Mode_GPIO_Port GPIOA
#define Pitch_Pin GPIO_PIN_6
#define Pitch_GPIO_Port GPIOA
#define ModeE7_Pin GPIO_PIN_7
#define ModeE7_GPIO_Port GPIOE
#define Yaw_Pin GPIO_PIN_13
#define Yaw_GPIO_Port GPIOE
#define TUI_Pin GPIO_PIN_14
#define TUI_GPIO_Port GPIOE
#define CAM_TX_Pin GPIO_PIN_10
#define CAM_TX_GPIO_Port GPIOB
#define CAM_RX_Pin GPIO_PIN_11
#define CAM_RX_GPIO_Port GPIOB
#define Debug_TX_Pin GPIO_PIN_9
#define Debug_TX_GPIO_Port GPIOA
#define Debug_RX_Pin GPIO_PIN_10
#define Debug_RX_GPIO_Port GPIOA
#define Right_TX_Pin GPIO_PIN_12
#define Right_TX_GPIO_Port GPIOC
#define Right_RX_Pin GPIO_PIN_2
#define Right_RX_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/*
 * ================= 舵机角度调试区 =================
 * 摄像头俯仰舵机（通道 1）的角度。与 Menu.c 里的夹爪姿态宏（MEMU_CLAW_*）
 * 是不同舵机的参数，调试时改这里即可；Menu.c 和 main.c 都用这些宏。
 * 注意：放在 main.c 里的 #define 其他 .c 文件看不到，所以统一定义到 main.h。
 */
#define MAIN_CAMERA_Y_SERVO_INDEX          (1U)
#define MAIN_CAMERA_Y_SEARCH_DEG           (70.0f)  /* 搜索/正常行驶的抬头角度 */
#define MAIN_CAMERA_Y_INSPECTION_DEG       (45.0f)  /* 低头复检角度 */
#define MAIN_CAMERA_Y_FIELD_DEG            (70.0f)  /* 场地模式俯仰角度 */
#define MAIN_CAMERA_Y_SMASH_DEG            (60.0f)  /* 原成簇撞散低头角度（正式流程未使用，调试模式仍输出该角度） */

/* 前面推台舵机（通道 3，PE14）：90° 默认铲刀贴地，120° 抬起。 */
#define MAIN_PUSHER_SERVO_INDEX            (3U)
#define MAIN_PUSHER_DOWN_DEG               (90.0f)
#define MAIN_PUSHER_UP_DEG                 (70.0f)

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
