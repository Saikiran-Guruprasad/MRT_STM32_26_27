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
#include <stdbool.h>
#include "CANSPI.h"
#include "MCP2515.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define wrist 9
#define CAN_FAIL 10000

#define QUAD_DATA 0b00010  //SEND QUAD DATAS
#define SENSORS_CHECK 0b11111 //SENSOR CHECK AT BEGINNING

#define HEARTBEAT 0b00000  //HEARTBEAT RECEIVED
#define HEARTBEATED 0b00001 //HEARTBEAT SENT

#define PWM 0b10010 //PWM TO BE RECEIVED
#define START_NODE 0b10100 //NODE START COMMAND

#define PWM_INTERRUPT 0b01010

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

#define CPR_ENC1 (1000*4)   // TIM3 encoder
#define CPR_ENC2 5000       // TIM2 encoder (matches Period = 4999)
#define dt 0.0001

#define BUSOFF_CHECK_PERIOD_MS 200

#define CMD_TTL_MS 200
#define CAN_TX_PERIOD_MS 10   // PLACEHOLDER: set your real quad-frame period
#define DEBOUNCE_TIME    20   // PLACEHOLDER: ms, set to your switch's bounce time

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;

/* USER CODE BEGIN PV */
volatile uint16_t adc_buf[2];

uint16_t enc1_count;
uint16_t enc2_count;

uCAN_MSG tx_quad_curr;
uCAN_MSG tx_sensor_check;

uCAN_MSG tx_heartbeat;
uCAN_MSG tx_pwminterrupt;

uCAN_MSG rx;

uint8_t timer = 0;
static volatile uint32_t counter = 0;
static volatile uint8_t heartbeater = 0;
static volatile uint32_t CAN_failed_counter = 0;
static uint32_t last_bussoff_check_tick = 0;
static volatile uint32_t tx_drop_count = 0;
volatile bool beat_pls = false;
//volatile bool start_node = false;
//volatile bool start_node_init = false;
volatile bool CAN_checker = false;

static volatile uint16_t pwm_left = 0;
static volatile uint16_t pwm_right = 0;
static volatile uint8_t dir_left = 0;
static volatile uint8_t dir_right = 0;

uint32_t last_can_tx_tick = 0;
uint32_t last_cmd_tick = 0;

static volatile uint32_t last_edge_left = 0, last_edge_right = 0;
static volatile uint32_t limit_edges_left = 0, limit_edges_right = 0;
static volatile uint32_t limit_stops = 0;
static uint8_t reported_left = 0, reported_right = 0;   // last limit-switch state sent in PWM_INTERRUPT

uint16_t pwm_msg_left = MAKE_ARBITRATION_ID(wrist, PWM);
uint16_t start_node_msg = MAKE_ARBITRATION_ID(wrist, START_NODE);

uint16_t quad_msg = MAKE_ARBITRATION_ID(wrist, QUAD_DATA);
uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(wrist, SENSORS_CHECK);

uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEATED);

uint16_t pwminterrupted_msg = MAKE_ARBITRATION_ID(wrist, PWM_INTERRUPT);

uint16_t angle[2] = {0,0};
uint16_t angle_last[2] = {0,0};
int16_t rpm_act[2] = {0,0};            // signed RPM, updated every RPM_PERIOD_MS
static uint16_t enc_last[2] = {0,0};
static uint32_t last_rpm_tick = 0;
#define RPM_PERIOD_MS 50

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

uint8_t dir_blocked(uint32_t channel, uint8_t dir);

void CAN_PWMInterrupt(void){
	tx_pwminterrupt.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_pwminterrupt.frame.id = pwminterrupted_msg;
	tx_pwminterrupt.frame.dlc = 2;
	tx_pwminterrupt.frame.data0 = reported_left;
	tx_pwminterrupt.frame.data1 = reported_right; // data0 = left switch (PB2), data1 = right switch (PB10), 1 = pressed
	if (!CANSPI_Transmit(&tx_pwminterrupt)) tx_drop_count++;
}

// telemetry only: report switch state changes over CAN (blocking itself is done by the EXTI and motor_set)
void limit_poll(void){
	uint8_t left  = dir_blocked(TIM_CHANNEL_3, 0);
	uint8_t right = dir_blocked(TIM_CHANNEL_4, 1);
	if (left != reported_left || right != reported_right){
		reported_left = left;
		reported_right = right;
		CAN_PWMInterrupt();
	}
}

void CAN_Send_QuadFrame(){
	enc1_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	enc2_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	angle[0] = enc1_count;
	angle[1] = enc2_count;

	tx_quad_curr.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_quad_curr.frame.id = quad_msg;
	tx_quad_curr.frame.dlc = 6;

	tx_quad_curr.frame.data0 = angle[0] & 0xFF;
	tx_quad_curr.frame.data1 = (angle[0] >> 8) & 0xFF; //explicit encoder

//	tx_quad_curr.frame.data0 = rpm_act[0] & 0xFF;
//	tx_quad_curr.frame.data1 = (rpm_act[0] >> 8) & 0xFF; //explicit encoder TO DECIDE WHETHER NEED TO USE RPM FOR ENCODERS OR SIMPLY QUADRATURE

	tx_quad_curr.frame.data2 = angle[1] & 0xFF;
	tx_quad_curr.frame.data3 = (angle[1] >> 8) & 0xFF; //drive encoder

//	tx_quad_curr.frame.data2 = rpm_act[1] & 0xFF;
//	tx_quad_curr.frame.data3 = (rpm_act[1] >> 8) & 0xFF; //drive encoder

	tx_quad_curr.frame.data4 = adc_buf[0] & 0xFF;
	tx_quad_curr.frame.data5 = (adc_buf[0] >> 8) & 0xFF;

	if (!CANSPI_Transmit(&tx_quad_curr)) tx_drop_count++;
}

void CAN_Heartbeat(void){
    if (beat_pls){
		tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
		tx_heartbeat.frame.id = heartbeated_msg;
		tx_heartbeat.frame.dlc = 1;
		tx_heartbeat.frame.data0 = heartbeater;
		beat_pls = false;
		if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
    }
}

void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

void motor_set(uint32_t channel, uint16_t pwm, uint8_t dir){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
		dir_left = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	}
	else {
		dir_right = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	}
	__HAL_TIM_SET_COMPARE(&htim5, channel, dir_blocked(channel, dir) ? 0 : pwm);
	__set_PRIMASK(primask);
}

// Per-motor limit: left motor (CH3) is limited by PB2 only when driving dir 0,
// right motor (CH4) is limited by PB10 only when driving dir 1.
uint8_t dir_blocked(uint32_t channel, uint8_t dir){
	if (channel == TIM_CHANNEL_3)
		return (dir == 0) && (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET);
	else
		return (dir == 1) && (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET);
}

void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

//void CAN_Send_SensorCheck(void){
//	tx_sensor_check.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//	tx_sensor_check.frame.id = sensor_check_msg;
//	tx_sensor_check.frame.dlc = 2;
//	tx_sensor_check.frame.data0 = status_as;
//	tx_sensor_check.frame.data1 = status_bn;
//	if (!CANSPI_Transmit(&tx_sensor_check)) tx_drop_count++;
//}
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
  MX_ADC1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */

  HAL_Delay(1000);
  CAN_checker = CANSPI_Initialize();
  HAL_Delay(1000);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, 2);
  __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);

  HAL_Delay(20);


  HAL_TIM_Base_Start(&htim1); // 1 MHz free-running counter used by delay_us()

  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

  last_bussoff_check_tick = HAL_GetTick();
  last_rpm_tick = last_bussoff_check_tick;
  last_can_tx_tick = HAL_GetTick();
  last_cmd_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
  /* USER CODE END WHILE */
	  limit_poll();
  /* USER CODE BEGIN 3 */

    if (CAN_failed_counter>=CAN_FAIL){
  	  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
  	  __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
  	  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_4,0);
  	  HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,0);
//  	  start_node = false;
    }

    if (HAL_GetTick() - last_cmd_tick >= CMD_TTL_MS){
  	  motors_stop(); // no PWM command for either motor -> stop both
    }

	if (HAL_GetTick() - last_can_tx_tick >= CAN_TX_PERIOD_MS){
	  last_can_tx_tick += CAN_TX_PERIOD_MS;
	  if (HAL_GetTick() - last_can_tx_tick >= CAN_TX_PERIOD_MS) last_can_tx_tick = HAL_GetTick(); // resync if we fell behind
	  	  CAN_Send_QuadFrame();
	  }
	if (counter==1000){
	  HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);
	  counter = 0;
	}

    if (HAL_GetTick() - last_bussoff_check_tick >= BUSOFF_CHECK_PERIOD_MS){
  	  last_bussoff_check_tick = HAL_GetTick();
  	  if (CANSPI_isBussOff()){
  		  CAN_checker = CANSPI_Initialize();
  	  }
    }

//    if (!start_node){
//	//  	  HAL_Delay(500);
//	//  	  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//	//  	  HAL_Delay(100);
//	//  	  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//	//  	  HAL_Delay(100);
//		  while(!CANSPI_Receive(&rx)){}
//		  if (rx.frame.id == start_node_msg){
//	//  		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//	//  		  HAL_Delay(100);
//	//  		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//	//  		  HAL_Delay(100);
//			  start_node = true;
//			  start_node_init = true;
//			  delay_us(50);
//		  }
//		  else if (rx.frame.id == sensor_check_msg){
////			  CAN_Send_SensorCheck();
//		  }
//		  else if (start_node_init){
//			  start_node = true;
//		  }
//    }

      HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, CAN_checker ? GPIO_PIN_SET : GPIO_PIN_RESET);

	  if (CANSPI_Receive(&rx)){
	      if (rx.frame.id == pwm_msg_left){
	          last_cmd_tick = HAL_GetTick();
	          CAN_failed_counter=0;
	          pwm_left = rx.frame.data1;
	          dir_left = rx.frame.data0;
	          pwm_right = rx.frame.data3;
	          dir_right = rx.frame.data2;
	          motor_set(TIM_CHANNEL_3, pwm_left, dir_left);
	          motor_set(TIM_CHANNEL_4, pwm_right, dir_right);
	      }
	  	  else if (rx.frame.id == heartbeat_msg){
	  		  CAN_failed_counter=0;
	  		  heartbeater = rx.frame.data0 + rx.frame.data1;
	  		  beat_pls = true;
	  		  CAN_Heartbeat();
	  	  }
	  }

	  /* Live RPM: signed count delta over real elapsed ms (not loop iterations) */
	  uint32_t rpm_now = HAL_GetTick();
	  if (rpm_now - last_rpm_tick >= RPM_PERIOD_MS){
		  uint16_t c1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
		  uint16_t c2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
		  int32_t d1 = (int16_t)(c1 - enc_last[0]);                 // TIM3: 16-bit wrap
		  int32_t d2 = (int32_t)c2 - (int32_t)enc_last[1];          // TIM2: wraps at 5000
		  if (d2 > 2500) d2 -= 5000; else if (d2 < -2500) d2 += 5000;
		  int32_t dms = (int32_t)(rpm_now - last_rpm_tick);
		  rpm_act[0] = (int16_t)(d1 * 60000 / (CPR_ENC1 * dms));
		  rpm_act[1] = (int16_t)(d2 * 60000 / (CPR_ENC2 * dms));
		  enc_last[0] = c1;
		  enc_last[1] = c2;
		  last_rpm_tick = rpm_now;
	  }

	  timer++;
	  counter++;
	  CAN_failed_counter++;
	  delay_us(100);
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
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 2;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 71;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 255;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim5, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|SPI_debug_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DIR1_Pin|DIR2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CAN_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 SPI_debug_Pin I2C_debug_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_13|SPI_debug_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : DIR1_Pin DIR2_Pin */
  GPIO_InitStruct.Pin = DIR1_Pin|DIR2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB2 PB10 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN_CS_Pin IMU_RST_Pin */
  GPIO_InitStruct.Pin = CAN_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : IMU_INT_Pin */
  GPIO_InitStruct.Pin = IMU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(IMU_INT_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// Per-motor limit switches: PB2 -> left motor (CH3) driving dir 0,
	// PB10 -> right motor (CH4) driving dir 1. On a pressed edge, zero only that motor's PWM.
	// Debounce: act on the first edge that reads pressed, ignore that switch's further edges for
	// DEBOUNCE_TIME ms. An edge that reads low (contact bounce) must not start the window.

	//do we need interrupt for wrist at all??
	uint32_t now = HAL_GetTick();
	uint32_t channel;
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2){ channel = TIM_CHANNEL_3; dir = 0; }
	else if (GPIO_Pin == GPIO_PIN_10){ channel = TIM_CHANNEL_4; dir = 1; }
	else return;
	if (htim5.Instance == NULL || !dir_blocked(channel, dir)) return; // TIM5 not set up yet / bounce, not pressed
	volatile uint32_t *last_edge = (channel == TIM_CHANNEL_3) ? &last_edge_left : &last_edge_right;
	if (now - *last_edge < DEBOUNCE_TIME) return;
	*last_edge = now;
	if (channel == TIM_CHANNEL_3) limit_edges_left++; else limit_edges_right++;
	if (((channel == TIM_CHANNEL_3) ? dir_left : dir_right) == dir && __HAL_TIM_GET_COMPARE(&htim5, channel)){
		__HAL_TIM_SET_COMPARE(&htim5, channel, 0);
		limit_stops++;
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
  TIM5->CCR3 = 0;                              /* motors off */
  TIM5->CCR4 = 0;
  GPIOA->BSRR = ((uint32_t)GPIO_PIN_4 | GPIO_PIN_5) << 16U; /* DIR low */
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
