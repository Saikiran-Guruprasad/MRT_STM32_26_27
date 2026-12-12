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
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#if 0 /* BNO055 IMU - disabled for AS5600 test */
#define BNO055_ADDR          (0x28 << 1)   /* ADR pin low; use 0x29 if ADR is high */

#define BNO055_CHIP_ID        0x00
#define BNO055_PAGE_ID        0x07
#define BNO055_GYR_DATA_X_LSB 0x14          /* gyro X,Y,Z then Euler H,R,P: 12 contiguous bytes */
#define BNO055_CALIB_STAT     0x35
#define BNO055_UNIT_SEL       0x3B
#define BNO055_OPR_MODE       0x3D
#define BNO055_PWR_MODE       0x3E

#define BNO055_ID             0xA0
#define BNO055_MODE_CONFIG    0x00
#define BNO055_MODE_NDOF      0x0C
#endif

#define AS5600_ADDR           (0x36 << 1)   /* fixed 7-bit address */

#define AS5600_STATUS         0x0B          /* STATUS, RAW ANGLE H/L, ANGLE H/L: 5 contiguous bytes */
#define AS5600_RAW_ANGLE      0x0C
#define AS5600_ANGLE          0x0E
#define AS5600_AGC            0x1A          /* AGC, MAGNITUDE H/L: 3 contiguous bytes */
#define AS5600_MAGNITUDE      0x1B

#define AS5600_STATUS_MD      (1U << 5)     /* magnet detected */
#define AS5600_STATUS_ML      (1U << 4)     /* magnet too weak */
#define AS5600_STATUS_MH      (1U << 3)     /* magnet too strong */

#define SAMPLE_PERIOD_MS      100
#define I2C_DMA_TIMEOUT_MS    50
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
#if 0 /* BNO055 IMU - disabled for AS5600 test */
static uint8_t bno_rx[12];                 /* DMA destination buffer */
#endif
static uint8_t as5600_rx[5];               /* DMA destination buffer */
static volatile uint8_t i2c_rx_done = 0;
static volatile uint8_t i2c_err = 0;
static char uart_buf[160];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_print(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

#if 0 /* BNO055 IMU - disabled for AS5600 test */
static HAL_StatusTypeDef bno_write(uint8_t reg, uint8_t val)
{
  return HAL_I2C_Mem_Write(&hi2c1, BNO055_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 50);
}

static HAL_StatusTypeDef bno_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, BNO055_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 50);
}

/* Formats a BNO055 value (16 LSB per unit) as fixed point with 2 decimals, without float printf. */
static void fmt_q4(char *out, size_t n, int16_t raw)
{
  int32_t v = (int32_t)raw * 100 / 16;
  char sign = (v < 0) ? '-' : ' ';
  if (v < 0) v = -v;
  snprintf(out, n, "%c%3ld.%02ld", sign, (long)(v / 100), (long)(v % 100));
}

static int bno055_init(void)
{
  uint8_t id = 0;

  HAL_Delay(700); /* power-on boot time */

  if (HAL_I2C_IsDeviceReady(&hi2c1, BNO055_ADDR, 3, 100) != HAL_OK)
  {
    snprintf(uart_buf, sizeof(uart_buf), "BNO055 not found at 0x%02X (I2C err 0x%lX)\r\n",
             BNO055_ADDR >> 1, (unsigned long)HAL_I2C_GetError(&hi2c1));
    uart_print(uart_buf);
    return -1;
  }

  if (bno_read(BNO055_CHIP_ID, &id, 1) != HAL_OK || id != BNO055_ID)
  {
    snprintf(uart_buf, sizeof(uart_buf), "CHIP_ID mismatch: 0x%02X (expected 0xA0)\r\n", id);
    uart_print(uart_buf);
    return -1;
  }
  uart_print("CHIP_ID OK (0xA0)\r\n");

  if (bno_write(BNO055_OPR_MODE, BNO055_MODE_CONFIG) != HAL_OK) goto fail;
  HAL_Delay(25);
  if (bno_write(BNO055_PAGE_ID, 0x00) != HAL_OK) goto fail;
  if (bno_write(BNO055_PWR_MODE, 0x00) != HAL_OK) goto fail;  /* normal power */
  if (bno_write(BNO055_UNIT_SEL, 0x00) != HAL_OK) goto fail;  /* m/s^2, dps, degrees */
  HAL_Delay(10);
  if (bno_write(BNO055_OPR_MODE, BNO055_MODE_NDOF) != HAL_OK) goto fail;
  HAL_Delay(20);

  uart_print("BNO055 in NDOF mode\r\n");
  return 0;

fail:
  snprintf(uart_buf, sizeof(uart_buf), "BNO055 config write failed (I2C err 0x%lX)\r\n",
           (unsigned long)HAL_I2C_GetError(&hi2c1));
  uart_print(uart_buf);
  return -1;
}
#endif

static HAL_StatusTypeDef as5600_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  return HAL_I2C_Mem_Read(&hi2c1, AS5600_ADDR, reg, I2C_MEMADD_SIZE_8BIT, buf, len, 50);
}

/* Formats a 12-bit AS5600 count (4096 per turn) as degrees with 2 decimals, without float printf. */
static void fmt_deg(char *out, size_t n, uint16_t raw12)
{
  uint32_t v = (uint32_t)raw12 * 36000U / 4096U;
  snprintf(out, n, "%3lu.%02lu", (unsigned long)(v / 100), (unsigned long)(v % 100));
}

static int as5600_init(void)
{
  uint8_t status = 0;

  if (HAL_I2C_IsDeviceReady(&hi2c1, AS5600_ADDR, 3, 100) != HAL_OK)
  {
    snprintf(uart_buf, sizeof(uart_buf), "AS5600 not found at 0x%02X (I2C err 0x%lX)\r\n",
             AS5600_ADDR >> 1, (unsigned long)HAL_I2C_GetError(&hi2c1));
    uart_print(uart_buf);
    return -1;
  }

  if (as5600_read(AS5600_STATUS, &status, 1) != HAL_OK)
  {
    snprintf(uart_buf, sizeof(uart_buf), "AS5600 STATUS read failed (I2C err 0x%lX)\r\n",
             (unsigned long)HAL_I2C_GetError(&hi2c1));
    uart_print(uart_buf);
    return -1;
  }

  snprintf(uart_buf, sizeof(uart_buf), "AS5600 found, STATUS 0x%02X: %s%s%s\r\n", status,
           (status & AS5600_STATUS_MD) ? "magnet detected " : "NO magnet ",
           (status & AS5600_STATUS_ML) ? "(too weak) " : "",
           (status & AS5600_STATUS_MH) ? "(too strong) " : "");
  uart_print(uart_buf);
  return 0;
}

static void i2c_recover(void)
{
  HAL_I2C_DeInit(&hi2c1);
  MX_I2C1_Init();
  i2c_rx_done = 0;
  i2c_err = 0;
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    i2c_rx_done = 1;
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (hi2c->Instance == I2C1)
  {
    i2c_err = 1;
  }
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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
#if 0 /* BNO055 IMU - disabled for AS5600 test */
  uart_print("\r\n=== BNO055 I2C DMA test ===\r\n");
  while (bno055_init() != 0)
  {
    uart_print("Retrying init in 1 s...\r\n");
    i2c_recover();
    HAL_Delay(1000);
  }
  uint8_t calib = 0;
#endif

  uart_print("\r\n=== AS5600 I2C DMA test ===\r\n");
  while (as5600_init() != 0)
  {
    uart_print("Retrying init in 1 s...\r\n");
    i2c_recover();
    HAL_Delay(1000);
  }

  uint32_t last_sample = HAL_GetTick();
  uint32_t xfer_start = 0;
  uint8_t xfer_busy = 0;
  uint32_t sample_count = 0;
  uint8_t agc = 0;
  uint16_t magnitude = 0;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

#if 0 /* BNO055 IMU - disabled for AS5600 test */
    /* Kick off a 12-byte DMA read: gyro X/Y/Z + Euler heading/roll/pitch */
    if (!xfer_busy && (now - last_sample) >= SAMPLE_PERIOD_MS)
    {
      last_sample = now;
      if (HAL_I2C_Mem_Read_DMA(&hi2c1, BNO055_ADDR, BNO055_GYR_DATA_X_LSB,
                               I2C_MEMADD_SIZE_8BIT, bno_rx, sizeof(bno_rx)) == HAL_OK)
      {
        xfer_busy = 1;
        xfer_start = now;
      }
      else
      {
        snprintf(uart_buf, sizeof(uart_buf), "DMA read start failed (I2C err 0x%lX)\r\n",
                 (unsigned long)HAL_I2C_GetError(&hi2c1));
        uart_print(uart_buf);
        i2c_recover();
      }
    }

    if (xfer_busy && i2c_rx_done)
    {
      xfer_busy = 0;
      i2c_rx_done = 0;

      int16_t gx = (int16_t)(bno_rx[1]  << 8 | bno_rx[0]);
      int16_t gy = (int16_t)(bno_rx[3]  << 8 | bno_rx[2]);
      int16_t gz = (int16_t)(bno_rx[5]  << 8 | bno_rx[4]);
      int16_t eh = (int16_t)(bno_rx[7]  << 8 | bno_rx[6]);
      int16_t er = (int16_t)(bno_rx[9]  << 8 | bno_rx[8]);
      int16_t ep = (int16_t)(bno_rx[11] << 8 | bno_rx[10]);

      /* Calibration status once a second (1 byte, blocking; bus is idle here) */
      if ((sample_count++ % 10) == 0)
      {
        bno_read(BNO055_CALIB_STAT, &calib, 1);
      }

      char sgx[12], sgy[12], sgz[12], seh[12], ser[12], sep[12];
      fmt_q4(sgx, sizeof(sgx), gx);
      fmt_q4(sgy, sizeof(sgy), gy);
      fmt_q4(sgz, sizeof(sgz), gz);
      fmt_q4(seh, sizeof(seh), eh);
      fmt_q4(ser, sizeof(ser), er);
      fmt_q4(sep, sizeof(sep), ep);

      snprintf(uart_buf, sizeof(uart_buf),
               "GYR[dps] X:%s Y:%s Z:%s | EUL[deg] H:%s R:%s P:%s | CAL s%u g%u a%u m%u\r\n",
               sgx, sgy, sgz, seh, ser, sep,
               (calib >> 6) & 3, (calib >> 4) & 3, (calib >> 2) & 3, calib & 3);
      uart_print(uart_buf);
    }
#endif

    /* Kick off a 5-byte DMA read: STATUS + RAW ANGLE + ANGLE */
    if (!xfer_busy && (now - last_sample) >= SAMPLE_PERIOD_MS)
    {
      last_sample = now;
      if (HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_ADDR, AS5600_STATUS,
                               I2C_MEMADD_SIZE_8BIT, as5600_rx, sizeof(as5600_rx)) == HAL_OK)
      {
        xfer_busy = 1;
        xfer_start = now;
      }
      else
      {
        snprintf(uart_buf, sizeof(uart_buf), "DMA read start failed (I2C err 0x%lX)\r\n",
                 (unsigned long)HAL_I2C_GetError(&hi2c1));
        uart_print(uart_buf);
        i2c_recover();
      }
    }

    if (xfer_busy && i2c_rx_done)
    {
      xfer_busy = 0;
      i2c_rx_done = 0;

      uint8_t  status = as5600_rx[0];
      uint16_t raw    = (uint16_t)((as5600_rx[1] & 0x0F) << 8 | as5600_rx[2]);
      uint16_t angle  = (uint16_t)((as5600_rx[3] & 0x0F) << 8 | as5600_rx[4]);

      /* AGC + magnitude once a second (3 bytes, blocking; bus is idle here) */
      if ((sample_count++ % 10) == 0)
      {
        uint8_t am[3];
        if (as5600_read(AS5600_AGC, am, sizeof(am)) == HAL_OK)
        {
          agc = am[0];
          magnitude = (uint16_t)((am[1] & 0x0F) << 8 | am[2]);
        }
      }

      char sdeg[12];
      fmt_deg(sdeg, sizeof(sdeg), angle);

      snprintf(uart_buf, sizeof(uart_buf),
               "AS5600 RAW:%4u ANG:%4u DEG:%s | MD%u ML%u MH%u | AGC:%3u MAG:%4u\r\n",
               raw, angle, sdeg,
               (status & AS5600_STATUS_MD) ? 1U : 0U,
               (status & AS5600_STATUS_ML) ? 1U : 0U,
               (status & AS5600_STATUS_MH) ? 1U : 0U,
               agc, magnitude);
      uart_print(uart_buf);
    }
    else if (xfer_busy && (i2c_err || (now - xfer_start) > I2C_DMA_TIMEOUT_MS))
    {
      snprintf(uart_buf, sizeof(uart_buf), "I2C %s, err 0x%lX - reinit\r\n",
               i2c_err ? "error" : "timeout", (unsigned long)HAL_I2C_GetError(&hi2c1));
      uart_print(uart_buf);
      xfer_busy = 0;
      i2c_recover();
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  /* I2C event/error IRQs so bus errors during DMA transfers reach HAL_I2C_ErrorCallback */
  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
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
