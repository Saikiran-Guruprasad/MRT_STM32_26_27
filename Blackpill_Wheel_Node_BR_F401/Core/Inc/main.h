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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
// Zero both motor PWMs (TIM5 CH3 and CH4, whichever motor each drives) by direct register writes: safe from
// Error_Handler and the fault handlers, where HAL state can't be trusted. TIM5 is hardware PWM
// and would otherwise keep the last duty running while the CPU spins.
static inline void motors_hard_off(void){
  TIM5->CCR3 = 0;
  TIM5->CCR4 = 0;
}

// Independent watchdog, register level (the HAL IWDG driver is not in this project).
// LSI ~32 kHz / 64 = 500 Hz, reload 249 -> ~0.5 s (0.34..0.94 s over the LSI spread).
// Frozen while the core is halted by the debugger. Start only after the boot delays.
static inline void iwdg_start(void){
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  IWDG->KR = 0xCCCC;          // start (LSI turns on by hardware)
  IWDG->KR = 0x5555;          // unlock PR/RLR
  IWDG->PR = 4;               // /64
  IWDG->RLR = 249;
  while (IWDG->SR) {}         // wait for PR/RLR to be taken
  IWDG->KR = 0xAAAA;          // reload
}

static inline void iwdg_feed(void){
  IWDG->KR = 0xAAAA;
}
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define SPI_debug_Pin GPIO_PIN_14
#define SPI_debug_GPIO_Port GPIOC
#define I2C_debug_Pin GPIO_PIN_15
#define I2C_debug_GPIO_Port GPIOC
#define OUTB2_Pin GPIO_PIN_0
#define OUTB2_GPIO_Port GPIOA
#define OUTA2_Pin GPIO_PIN_1
#define OUTA2_GPIO_Port GPIOA
#define DIR1_Pin GPIO_PIN_4
#define DIR1_GPIO_Port GPIOA
#define DIR2_Pin GPIO_PIN_5
#define DIR2_GPIO_Port GPIOA
#define OUTB1_Pin GPIO_PIN_6
#define OUTB1_GPIO_Port GPIOA
#define OUTA1_Pin GPIO_PIN_7
#define OUTA1_GPIO_Port GPIOA
#define CURR_SENS_OUT_Pin GPIO_PIN_0
#define CURR_SENS_OUT_GPIO_Port GPIOB
#define CURR_SENS_OUTB1_Pin GPIO_PIN_1
#define CURR_SENS_OUTB1_GPIO_Port GPIOB
#define CAN_CS_Pin GPIO_PIN_12
#define CAN_CS_GPIO_Port GPIOB
#define IMU_RST_Pin GPIO_PIN_8
#define IMU_RST_GPIO_Port GPIOB
#define IMU_INT_Pin GPIO_PIN_9
#define IMU_INT_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
