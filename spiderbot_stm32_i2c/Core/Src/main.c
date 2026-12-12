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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define pcaAdd1 0x80
#define pcaAdd2 0x82
#define pcaMode 0x00
#define LED0_startRegister 0x06
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
uint8_t header;
uint8_t count;
uint8_t rx_buf[48];   // 18 servos × 2 bytes = 36 max
uint16_t angle_pwm[24];
uint8_t checksum;
uint8_t prescale_add = 0xFE;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void PCA9685_MOTOR_Init_1(void) {
    uint8_t mode1 = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, pcaMode, 1, &mode1, 1, HAL_MAX_DELAY);
    HAL_Delay(3);
}

void PCA9685_MOTOR_Init_2(void) {
    uint8_t mode1 = 0x00;
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, pcaMode, 1, &mode1, 1, HAL_MAX_DELAY);
    HAL_Delay(3);
}
//// Set PWM frequency for Motors
void PCA9685_MOTOR_SetFrequency_1(uint16_t freq) {
    uint8_t prescale = (uint8_t)(25000000.0 / (4096 * freq) - 1);

    uint8_t oldmode;
    HAL_I2C_Mem_Read(&hi2c1, pcaAdd1, pcaMode, 1, &oldmode, 1, HAL_MAX_DELAY);

    uint8_t newmode = (oldmode & 0x7F) | 0x10; // Sleep (make reset 0 and sleep bit 1)
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, pcaMode, 1, &newmode, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, prescale_add, 1, &prescale, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, pcaMode, 1, &oldmode, 1, HAL_MAX_DELAY);
    HAL_Delay(3);

    uint8_t mode = oldmode | 0xA0; // Auto-increment
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, pcaMode, 1, &mode, 1, HAL_MAX_DELAY);
}

void PCA9685_MOTOR_SetFrequency_2(uint16_t freq) {
    uint8_t prescale = (uint8_t)(25000000.0 / (4096 * freq) - 1);

    uint8_t oldmode;
    HAL_I2C_Mem_Read(&hi2c1, pcaAdd2, pcaMode, 1, &oldmode, 1, HAL_MAX_DELAY);

    uint8_t newmode = (oldmode & 0x7F) | 0x10; // Sleep (make reset 0 and sleep bit 1)
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, pcaMode, 1, &newmode, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, prescale_add, 1, &prescale, 1, HAL_MAX_DELAY);
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, pcaMode, 1, &oldmode, 1, HAL_MAX_DELAY);
    HAL_Delay(3);

    uint8_t mode = oldmode | 0xA0; // Auto-increment
    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, pcaMode, 1, &mode, 1, HAL_MAX_DELAY);
}
//
void PCA9685_MOTOR_SetPWM_1(uint8_t channel, uint16_t on, uint16_t off) {
    uint8_t data[4];
    data[0] = on & 0xFF; //last 8 bits on LED_ON_L
    data[1] = on >> 8; //top 8 (last 4 of those) on LED_ON_H
    data[2] = off & 0xFF; //last 8 bits on LED_OFF_L
    data[3] = off >> 8; //top 8 (last 4 of those) on LED_OFF_H

    HAL_I2C_Mem_Write(&hi2c1, pcaAdd1, LED0_startRegister + 4*channel, 1, data, 4, HAL_MAX_DELAY);
}

void PCA9685_MOTOR_SetPWM_2(uint8_t channel, uint16_t on, uint16_t off) {
    uint8_t data[4];
    data[0] = on & 0xFF; //last 8 bits on LED_ON_L
    data[1] = on >> 8; //top 8 (last 4 of those) on LED_ON_H
    data[2] = off & 0xFF; //last 8 bits on LED_OFF_L
    data[3] = off >> 8; //top 8 (last 4 of those) on LED_OFF_H

    HAL_I2C_Mem_Write(&hi2c1, pcaAdd2, LED0_startRegister + 4*channel, 1, data, 4, HAL_MAX_DELAY);
}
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
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  PCA9685_MOTOR_Init_1();
  PCA9685_MOTOR_Init_2();

  PCA9685_MOTOR_SetFrequency_1(50);
  PCA9685_MOTOR_SetFrequency_2(50);

  PCA9685_MOTOR_SetPWM_1(0, 0, 307);
  PCA9685_MOTOR_SetPWM_1(1, 0, 307);
  PCA9685_MOTOR_SetPWM_1(2, 0, 307);
  PCA9685_MOTOR_SetPWM_1(3, 0, 307);
  PCA9685_MOTOR_SetPWM_1(4, 0, 307);
  PCA9685_MOTOR_SetPWM_1(5, 0, 307);
  PCA9685_MOTOR_SetPWM_1(6, 0, 307);
  PCA9685_MOTOR_SetPWM_1(9, 0, 307);
  PCA9685_MOTOR_SetPWM_1(8, 0, 307);

  PCA9685_MOTOR_SetPWM_2(0, 0, 307);
  PCA9685_MOTOR_SetPWM_2(1, 0, 307);
  PCA9685_MOTOR_SetPWM_2(2, 0, 307);
  PCA9685_MOTOR_SetPWM_2(3, 0, 307);
  PCA9685_MOTOR_SetPWM_2(4, 0, 307);
  PCA9685_MOTOR_SetPWM_2(5, 0, 307);
  PCA9685_MOTOR_SetPWM_2(6, 0, 307);
  PCA9685_MOTOR_SetPWM_2(7, 0, 307);
  PCA9685_MOTOR_SetPWM_2(8, 0, 307);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  do {
	  	    HAL_UART_Receive(&huart1, &header, 1, HAL_MAX_DELAY);
	  	    } while (header != 0xAA);

	  	    // 2. Read count
	  	    HAL_UART_Receive(&huart1, &count, 1, 100);
	  	    if (count > 24) continue;  // sanity check

	  	    // 3. Read payload (count × 2 bytes) into raw buffer
	  	    uint16_t payload_size = count * 2;
	  	    HAL_UART_Receive(&huart1, rx_buf, payload_size, 100);

	  	    // 4. Read checksum
	  	    HAL_UART_Receive(&huart1, &checksum, 1, 100);

	  	    // 5. Verify additive checksum (must match Python side)
	  	    uint8_t chk = count;
	  	    for (uint16_t i = 0; i < payload_size; i++){
	  	        chk += rx_buf[i];
	  	    }

	  	    if (chk == checksum){
	  	        // 6. Reconstruct uint16 values (little-endian)
	  	        for (uint8_t i = 0; i < count; i++){
	  	            angle_pwm[i] = rx_buf[2*i] | (rx_buf[2*i + 1] << 8);
	  	        }
				PCA9685_MOTOR_SetPWM_1(0, 0, angle_pwm[0]);
				PCA9685_MOTOR_SetPWM_1(1, 0, angle_pwm[1]);
				PCA9685_MOTOR_SetPWM_1(2, 0, angle_pwm[2]);
				PCA9685_MOTOR_SetPWM_1(3, 0, angle_pwm[3]);
				PCA9685_MOTOR_SetPWM_1(4, 0, angle_pwm[4]);
				PCA9685_MOTOR_SetPWM_1(5, 0, angle_pwm[5]);
				PCA9685_MOTOR_SetPWM_1(6, 0, angle_pwm[6]);
				PCA9685_MOTOR_SetPWM_1(9, 0, angle_pwm[7]);
				PCA9685_MOTOR_SetPWM_1(8, 0, angle_pwm[8]);

				PCA9685_MOTOR_SetPWM_2(0, 0, angle_pwm[9]);
				PCA9685_MOTOR_SetPWM_2(1, 0, angle_pwm[10]);
				PCA9685_MOTOR_SetPWM_2(2, 0, angle_pwm[11]);
				PCA9685_MOTOR_SetPWM_2(3, 0, angle_pwm[12]);
				PCA9685_MOTOR_SetPWM_2(4, 0, angle_pwm[13]);
				PCA9685_MOTOR_SetPWM_2(5, 0, angle_pwm[14]);
				PCA9685_MOTOR_SetPWM_2(6, 0, angle_pwm[15]);
				PCA9685_MOTOR_SetPWM_2(7, 0, angle_pwm[16]);
				PCA9685_MOTOR_SetPWM_2(8, 0, angle_pwm[17]);
	  	        // 7. Print to PuTTY
	  	        char msg[256];
	  	        int len = sprintf(msg, "PWM Values: ");
	  	        for (uint8_t i = 0; i < count; i++){
	  	            len += sprintf(msg + len, "%u ", angle_pwm[i]);
	  	        }
	  	        len += sprintf(msg + len, "\r\n");
	  	        HAL_UART_Transmit(&huart2, (uint8_t *)msg, len, 1000);
	  	    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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

#ifdef  USE_FULL_ASSERT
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
