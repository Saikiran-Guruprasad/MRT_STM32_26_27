/* USER CODE BEGIN Header */
/**
  **************************
  * @file           : main.c
  * @brief          : Main program body
  **************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  **************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "CANSPI.h"
#include "MCP2515.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define BNO_AD (0x28 << 1)
#define AS5600_AD (0x36 << 1)

#define ANGLE_REG 0x0E
#define AS_STATUS_REG 0x0B
#define ANG_VEL 0x14
#define BN_STATUS_REG 0x39

#define BNO_CHIP_ID_REG 0x00
#define BNO_CHIP_ID 0xA0
#define BNO_PAGE_ID_REG 0x07
#define BNO_OPR_MODE_REG 0x3D
#define BNO_MODE_CONFIG 0x00
#define BNO_MODE_NDOF 0x0C

#define I2C_SEQ_PERIOD_MS 10    // one AS5600 + BNO055 read sequence every 10 ms
#define I2C_STEP_TIMEOUT_MS 20  // a single DMA read taking longer than this = bus stuck -> recover
#define BNO_RETRY_MS 1000       // re-init the BNO055 this often while it isn't responding

#define UART_DBG_PERIOD_MS 100  // IMU debug line on USART1 (PA9 TX, 115200 8N1) at 10 Hz

#define RPI 0
#define FR 1
#define FL 2
#define BR 3
#define BL 4

//#define EXPLICIT_QUAD  0b00000
//#define EXPLICIT_MAGN  0b00001
//#define EXPLICIT_IMU   0b00010
//#define EXPLICIT_ACS   0b00011
//#define DRIVE_QUAD     0b00100
//#define DRIVE_ACS      0b00101
//#define EXPLICIT_PWM   0b00110
//#define DRIVE_PWM      0b00111
//#define EXPLICIT_DIRN  0b01000
//#define DRIVE_DIRN     0b01001
//#define STATUS         0b01010
//#define HEARTBEAT      0b11111

#define MOTOR_DATA 0b00000
#define SENSOR_DATA 0b00001
#define SENSORS_CHECK 0b00011

#define HEARTBEAT 0b00010 //ritvik sends
#define HEARTBEATED 0b00110 //send back

#define EXPLICIT_PWM 0b00111
#define DRIVE_PWM 0b01000
#define START_NODE 0b10100

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

//#define CAN_FAIL 10000 // comms-loss failsafe disabled for testing
#define CAN_TX_PERIOD_MS 500 // 2 Hz telemetry
#define CMD_TTL_MS 200 // both motors stop if no PWM command (for either motor) arrives within this time
#define BUSOFF_CHECK_PERIOD_MS 200

#define PWM_INTERRUPT 0b01010

#define DEBOUNCE_TIME 20 //in ms

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c1_tx;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
typedef enum {
    I2C_IDLE,
    I2C_AS_STATUS,
    I2C_AS_ANGLE,
    I2C_BNO_STATUS,
    I2C_BNO_ANGVEL
} I2C_SeqState;

// the sequence is stepped from the main loop (i2c_poll); the DMA callbacks only raise these flags
static I2C_SeqState i2c_state = I2C_IDLE;
static bool i2c_in_flight = false; // a DMA read for i2c_state has been started and not yet finished
static volatile bool i2c_step_done = false, i2c_step_err = false;
static uint32_t i2c_step_tick = 0, i2c_seq_tick = 0, bno_retry_tick = 0;
uint8_t status_as, status_bn;
uint8_t angle[2], angvel[2];

uint8_t status_as_buf, status_bn_buf;
uint8_t angle_buf[2], angvel_buf[2];
// I2C diagnostics (Live Expressions; bno_ok and the error count also go out in the SENSORS_CHECK reply)
volatile bool bno_ok = false;  // BNO055 answered with CHIP_ID 0xA0 and is in NDOF, drives PC15
volatile bool as_ok = false;   // AS5600 answered in the last round (a missing one is skipped)
volatile uint32_t i2c_err_count = 0; // bus faults that needed a recovery (not plain NACKs)

// UART debug: one text line is formatted every UART_DBG_PERIOD_MS and pushed out a byte at a time
// from the main loop (no USART1 IRQ/DMA configured), so it never blocks motor/CAN handling
static char uart_dbg_buf[128];
static uint16_t uart_dbg_len = 0, uart_dbg_pos = 0;
static uint32_t last_uart_dbg_tick = 0;

uint16_t adc_buf[2];

uint16_t enc1_count;
uint16_t enc2_count;

uCAN_MSG tx_motor;
uCAN_MSG tx_sensor;
uCAN_MSG tx_sensor_check;

uCAN_MSG tx_heartbeat;
uCAN_MSG tx_pwminterrupt;

uCAN_MSG rx;

static uint32_t last_can_tx_tick = 0;
static volatile uint32_t counter = 0;
static volatile uint16_t heartbeater = 0;
//static volatile uint32_t CAN_failed_counter = 0;
static uint32_t last_bussoff_check_tick = 0;
static volatile uint32_t last_cmd_tick = 0; // time of the last EXPLICIT_PWM / DRIVE_PWM frame
static volatile uint32_t tx_drop_count = 0;
//volatile bool beat_pls = false;
volatile bool start_node = false;
volatile bool start_node_init = false;
volatile bool CAN_checker = false;
// CAN diagnostics, refreshed every BUSOFF_CHECK_PERIOD_MS (watch in the debugger's Live Expressions)
volatile uint8_t can_tec = 0, can_rec = 0, can_eflg = 0;
volatile uint32_t can_init_attempts = 0;

uint16_t nm[2];

//void decode_id(uint16_t arb_id){
//	uint16_t node = (arb_id >> 5) & 0b00111111;
//	uint16_t msg = arb_id & 0b00011111;
//	nm[0] = node;
//	nm[1] = msg;
//}
//
//uint16_t cast_to_arbid(uint16_t id){
// return (id & 0b11111111111);
//}

uint16_t exp_pwm_msg = MAKE_ARBITRATION_ID(FR,EXPLICIT_PWM);
uint16_t dr_pwm_msg = MAKE_ARBITRATION_ID(FR,DRIVE_PWM);
uint16_t start_node_msg = MAKE_ARBITRATION_ID(FR,START_NODE);
//
//uint16_t exp_dirn_msg = MAKE_ARBITRATION_ID(FR, EXPLICIT_DIRN);
//uint16_t dr_dirn_msg = MAKE_ARBITRATION_ID(FR, DRIVE_DIRN);
//
//uint16_t exp_acs_msg = MAKE_ARBITRATION_ID(FR,EXPLICIT_ACS);
//uint16_t dr_acs_msg = MAKE_ARBITRATION_ID(FR, DRIVE_ACS);
//
//uint16_t exp_quad_msg = MAKE_ARBITRATION_ID(FR,EXPLICIT_QUAD);
//uint16_t dr_quad_msg = MAKE_ARBITRATION_ID(FR, DRIVE_QUAD);
//
//uint16_t imu_msg = MAKE_ARBITRATION_ID(FR,EXPLICIT_IMU);
//uint16_t mag_msg = MAKE_ARBITRATION_ID(FR,EXPLICIT_MAGN);
//
//uint16_t status_msg = MAKE_ARBITRATION_ID(FR, STATUS);

uint16_t motor_msg = MAKE_ARBITRATION_ID(FR, MOTOR_DATA);
uint16_t sensor_msg = MAKE_ARBITRATION_ID(FR, SENSOR_DATA);
uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(FR, SENSORS_CHECK);

uint16_t pwminterrupted_msg = MAKE_ARBITRATION_ID(FR,PWM_INTERRUPT);

uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(FR, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(FR, HEARTBEATED);

// per-switch tick of the last accepted EXTI edge (uint32_t to match HAL_GetTick)
static volatile uint32_t last_edge_left = 0, last_edge_right = 0;

// Limit switches: PB2 = left (blocks dir 0), PB10 = right (blocks dir 1), HIGH = pressed (switch to 3V3, pull-down).
// Press: the EXTI callback zeroes the PWM of every motor moving into the switch, immediately.
// A PWM command toward a pressed switch is read but applied as 0; away from it runs normally.
// Release is not tracked: the pin is read at each command, so a released switch unblocks itself.
static uint8_t reported_left = 0, reported_right = 0;   // last state sent in PWM_INTERRUPT
// commanded state per motor (explicit = TIM5 CH3 / PA4, drive = TIM5 CH4 / PA5)
static volatile uint8_t cmd_dir_exp = 0, cmd_dir_dr = 0;
// diagnostics for the debugger's Live Expressions: EXTI edges seen and actual blocks applied
volatile uint32_t limit_edges_left = 0, limit_edges_right = 0;
volatile uint32_t limit_stops = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM5_Init(void);
static void MX_TIM1_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

// The address phase of HAL_I2C_Mem_Read_DMA is blocking with HAL_GetTick() timeouts, so it must not
// be started from the DMA ISR (prio 0, SysTick can't advance there). Callbacks only set flags.
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C1) return;
    i2c_step_done = true;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C1) return;
    i2c_step_err = true;
}

static void i2c_gpio_delay(void){
	for (volatile uint32_t d = 0; d < 200; d++); // ~5 us at 72 MHz, no timer needed (TIM1 may not be running yet)
}

// Free a slave that holds SDA low (e.g. reset mid-transfer): clock SCL up to 9 times, send a STOP,
// then re-init I2C1 (its MspInit puts PB6/PB7 back to AF and re-links the DMA streams).
static void i2c_bus_recover(void){
	GPIO_InitTypeDef g = {0};
	HAL_I2C_DeInit(&hi2c1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
	g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
	g.Mode = GPIO_MODE_OUTPUT_OD;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOB, &g);
	for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET; i++){
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); i2c_gpio_delay();
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); i2c_gpio_delay();
	}
	// STOP: SDA low -> high while SCL is high
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); i2c_gpio_delay();
	MX_I2C1_Init();
}

// Blocking BNO055 bring-up: wait for CHIP_ID (the chip needs ~650 ms after power-up), then NDOF.
// Only call while no DMA read is in flight (i2c_state == I2C_IDLE).
static bool bno_init(uint32_t timeout_ms){
	uint8_t v;
	uint32_t start = HAL_GetTick();
	while (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_CHIP_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK
			|| v != BNO_CHIP_ID){
		if (HAL_GetTick() - start >= timeout_ms) return false;
		HAL_Delay(10);
	}
	v = 0;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_PAGE_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	if ((v & 0x0F) == BNO_MODE_NDOF) return true; // already running (e.g. after a bus glitch)
	if (v & 0x0F){ // another fusion mode: go through CONFIG first (19 ms switch time)
		v = BNO_MODE_CONFIG;
		if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
		HAL_Delay(25);
	}
	v = BNO_MODE_NDOF;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	HAL_Delay(20); // CONFIG -> NDOF takes 7 ms
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	return (v & 0x0F) == BNO_MODE_NDOF;
}

static HAL_StatusTypeDef i2c_start_step(I2C_SeqState st){
	i2c_step_done = false;
	i2c_step_err = false;
	i2c_step_tick = HAL_GetTick();
	switch (st){
		case I2C_AS_STATUS:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_AD, AS_STATUS_REG, I2C_MEMADD_SIZE_8BIT, &status_as_buf, 1);
		case I2C_AS_ANGLE:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_AD, ANGLE_REG, I2C_MEMADD_SIZE_8BIT, angle_buf, 2);
		case I2C_BNO_STATUS:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, BN_STATUS_REG, I2C_MEMADD_SIZE_8BIT, &status_bn_buf, 1);
		case I2C_BNO_ANGVEL:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, ANG_VEL, I2C_MEMADD_SIZE_8BIT, angvel_buf, 2);
		default:
			return HAL_ERROR;
	}
}

// The step in i2c_state failed; returns the step to run next. A plain NACK (device absent) leaves
// the bus idle, so only a stuck bus (BUSY / timeout) or a real bus error gets a recovery.
// A missing AS5600 just skips to the BNO055; a failing BNO055 ends the round and is re-inited later.
static I2C_SeqState i2c_step_failed(bool stuck){
	if (stuck || (hi2c1.ErrorCode & ~HAL_I2C_ERROR_AF)){
		i2c_err_count++;
		i2c_bus_recover();
	}
	if (i2c_state == I2C_AS_STATUS || i2c_state == I2C_AS_ANGLE){
		as_ok = false;
		status_as = 0;
		angle[0] = angle[1] = 0;
		return bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
	}
	bno_ok = false;
	bno_retry_tick = HAL_GetTick();
	return I2C_IDLE;
}

// main-loop I2C sequencer, one step per call: AS5600 status + angle, then (if bno_ok) BNO055
// status + gyro. Each device's values are published as soon as its own reads succeed.
static void i2c_poll(void){
	uint32_t now = HAL_GetTick();

	if (i2c_state == I2C_IDLE){
		if (!bno_ok && now - bno_retry_tick >= BNO_RETRY_MS){
			bno_retry_tick = now;
			bno_ok = bno_init(0); // single attempt, ~50 ms worst case
		}
		if (now - i2c_seq_tick < I2C_SEQ_PERIOD_MS) return;
		i2c_seq_tick = now;
		i2c_state = I2C_AS_STATUS;
	}

	if (!i2c_in_flight){
		// after a NACK the HAL aborts the RX DMA; wait for that abort to finish before the next start
		if (hi2c1.hdmarx->State != HAL_DMA_STATE_READY){
			if (now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS) i2c_state = i2c_step_failed(true);
			return;
		}
		HAL_StatusTypeDef st = i2c_start_step(i2c_state);
		if (st == HAL_OK) i2c_in_flight = true;
		else i2c_state = i2c_step_failed(st == HAL_BUSY);
		return;
	}

	if (i2c_step_err || (!i2c_step_done && now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS)){
		i2c_in_flight = false;
		i2c_state = i2c_step_failed(!i2c_step_err);
		return;
	}
	if (!i2c_step_done) return;
	i2c_in_flight = false;

	switch (i2c_state){
		case I2C_AS_STATUS:
			i2c_state = I2C_AS_ANGLE;
			break;
		case I2C_AS_ANGLE:
			as_ok = true;
			status_as = status_as_buf;
			angle[0] = angle_buf[0]; // 0x0E: ANGLE bits 11:8
			angle[1] = angle_buf[1]; // 0x0F: ANGLE bits 7:0
			i2c_state = bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
			break;
		case I2C_BNO_STATUS:
			i2c_state = I2C_BNO_ANGVEL;
			break;
		case I2C_BNO_ANGVEL:
			status_bn = status_bn_buf;
			angvel[0] = angvel_buf[0];
			angvel[1] = angvel_buf[1];
			i2c_state = I2C_IDLE;
			break;
		default:
			i2c_state = I2C_IDLE;
			break;
	}
}

// IMU (and AS5600) values as sent in the SENSOR_DATA frame, as text on USART1. Example:
// IMU ok=1 sys=5 gx_raw=-12 gx_mdps=-750 | AS ok=1 st=0x20 ang=1234 | i2c_err=0
static void uart_dbg_poll(void){
	if (uart_dbg_pos < uart_dbg_len){
		if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE)) huart1.Instance->DR = uart_dbg_buf[uart_dbg_pos++];
		return;
	}
	if (HAL_GetTick() - last_uart_dbg_tick < UART_DBG_PERIOD_MS) return;
	last_uart_dbg_tick = HAL_GetTick();

	int16_t gx = (int16_t)(angvel[0] | (angvel[1] << 8)); // GYR_DATA_X, 16 LSB = 1 dps
	uint16_t ang = ((angle[0] & 0x0F) << 8) | angle[1];   // AS5600 ANGLE, 12 bit
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf),
			"IMU ok=%u sys=%u gx_raw=%d gx_mdps=%ld | AS ok=%u st=0x%02X ang=%u | i2c_err=%lu\r\n",
			bno_ok ? 1u : 0u, (unsigned)status_bn, gx, (long)gx * 125 / 2,
			as_ok ? 1u : 0u, (unsigned)status_as, (unsigned)ang, (unsigned long)i2c_err_count);
	if (n < 0) return;
	uart_dbg_len = (n < (int)sizeof(uart_dbg_buf)) ? n : sizeof(uart_dbg_buf) - 1;
	uart_dbg_pos = 0;
}

void CAN_Send_MotorFrame(void){
	enc1_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	enc2_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

    tx_motor.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_motor.frame.id = motor_msg;
    tx_motor.frame.dlc = 8;
    tx_motor.frame.data0 = enc1_count & 0xFF;
    tx_motor.frame.data1 = (enc1_count >> 8) & 0xFF; //explicit encoder

    tx_motor.frame.data2 = enc2_count & 0xFF;
    tx_motor.frame.data3 = (enc2_count >> 8) & 0xFF; //drive encoder

    tx_motor.frame.data4 = adc_buf[0] & 0xFF;
    tx_motor.frame.data5 = (adc_buf[0] >> 8) & 0xFF; //explicit current

    tx_motor.frame.data6 = adc_buf[1] & 0xFF;
    tx_motor.frame.data7 = (adc_buf[1] >> 8) & 0xFF; //drive current

    if (!CANSPI_Transmit(&tx_motor)) tx_drop_count++;

    tx_sensor.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_sensor.frame.id = sensor_msg;
    tx_sensor.frame.dlc = 4;
	tx_sensor.frame.data0 = angle[1];  //LSB TO MSB (AS5600 sends MSB first)
	tx_sensor.frame.data1 = angle[0];

	tx_sensor.frame.data2 = angvel[0]; //LSB TO MSB
	tx_sensor.frame.data3 = angvel[1];

	//tx_sensor.frame.data2 = status_as; //LSB TO MSG
    if (!CANSPI_Transmit(&tx_sensor)) tx_drop_count++;

//    if (beat_pls){
//		tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//		tx_heartbeat.frame.id = heartbeat_msg;
//		tx_heartbeat.frame.dlc = 1;
//		tx_heartbeat.frame.data0 = heartbeater;
//		beat_pls = false;
//		CANSPI_Transmit(&tx_heartbeat);
//    }

//    tx_imu.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//    tx_imu.frame.id = imu_msg;
//    tx_imu.frame.dlc = 2;
//	tx_imu.frame.data0 = angvel[0]; //LSB TO MSB
//	tx_imu.frame.data1 = angvel[1];
//	//tx_imu.frame.data2 = status_bn;
//    CANSPI_Transmit(&tx_imu);

//    tx_exp_acs.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//    tx_exp_acs.frame.id = exp_acs_msg;
//    tx_exp_acs.frame.dlc = 2;
//    tx_exp_acs.frame.data0 = adc_buf[0] & 0xFF;
//    tx_exp_acs.frame.data1 = (adc_buf[0] >> 8) & 0xFF;
//    CANSPI_Transmit(&tx_exp_acs);

//    tx_dr_acs.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//    tx_dr_acs.frame.id = dr_acs_msg;
//    tx_dr_acs.frame.dlc = 2;
//    tx_dr_acs.frame.data0 = adc_buf[1] & 0xFF;
//    tx_dr_acs.frame.data1 = (adc_buf[1] >> 8) & 0xFF;
//    CANSPI_Transmit(&tx_dr_acs);

//    tx_exp_quad.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//    tx_exp_quad.frame.id = exp_quad_msg;
//    tx_exp_quad.frame.dlc = 2;
//    tx_exp_quad.frame.data0 = enc1_count & 0xFF;
//    tx_exp_quad.frame.data1 = (enc1_count >> 8) & 0xFF;
//    CANSPI_Transmit(&tx_exp_quad);

}

void CAN_Send_SensorCheck(void){
	tx_sensor_check.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensor_check.frame.id = sensor_check_msg;
	tx_sensor_check.frame.dlc = 4;
	tx_sensor_check.frame.data0 = status_as; // AS5600 STATUS: bit5 MD = magnet detected
	tx_sensor_check.frame.data1 = status_bn; // BNO055 SYS_STATUS: 5 = fusion running
	tx_sensor_check.frame.data2 = bno_ok ? 1 : 0;
	tx_sensor_check.frame.data3 = i2c_err_count & 0xFF;
	if (!CANSPI_Transmit(&tx_sensor_check)) tx_drop_count++;
}

//void status_check(){
//	tx_stat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
//	tx_stat.frame.id = status_msg;
//	tx_stat.frame.dlc = HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_AD, ANGLE_REG, I2C_MEMADD_SIZE_8BIT, angle, 2);
//	//to check what kinds of status check we need to implement, as of now its hardwired into the code
//}

//int heartbeat(int a, int b){
//	return (a+b);
//}
void decode_id(uint16_t arb_id){
	uint16_t node = (arb_id >> 5) & 0b00111111;
	uint16_t msg = arb_id & 0b00011111;
	nm[0] = node;
	nm[1] = msg;
}

uint16_t cast_to_arbid(uint16_t id){
 return (id & 0b11111111111);
}

void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

void CAN_PWMInterrupt(){
	tx_pwminterrupt.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_pwminterrupt.frame.id = pwminterrupted_msg;
	tx_pwminterrupt.frame.dlc = 2;
	tx_pwminterrupt.frame.data0 = reported_left;
	tx_pwminterrupt.frame.data1 = reported_right; //data0 = left limit switch, data1 = right switch (1 = pressed)
	if (!CANSPI_Transmit(&tx_pwminterrupt)) tx_drop_count++;
}

// 1 if the switch on that side is pressed (pulled high): dir 0 -> left (PB2), dir 1 -> right (PB10)
static uint8_t dir_blocked(uint8_t dir){
	return HAL_GPIO_ReadPin(GPIOB, (dir == 0) ? GPIO_PIN_2 : GPIO_PIN_10) == GPIO_PIN_SET;
}

void CAN_Heartbeat(void){
	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = 2;
	tx_heartbeat.frame.data0 = heartbeater & 0xFF;        // LSB
	tx_heartbeat.frame.data1 = (heartbeater >> 8) & 0xFF; // MSB
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
}

// TTL expiry: zero both PWMs, leave DIR pins and cmd_dir_* as commanded
static void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of one motor (TIM_CHANNEL_3 = explicit, TIM_CHANNEL_4 = drive), forced to 0 if
// that direction is blocked. Interrupts are off so a switch press can't land between the check
// and the compare write and be overwritten.
static void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
		cmd_dir_exp = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else {
		cmd_dir_dr = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	}
	__HAL_TIM_SET_COMPARE(&htim5, channel, dir_blocked(dir) ? 0 : pwm);
	__set_PRIMASK(primask);
}

// telemetry only: report switch state changes over CAN (blocking is done by the EXTI and motor_set)
static void limit_poll(void){
	uint8_t left = dir_blocked(0);
	uint8_t right = dir_blocked(1);
	if (left != reported_left || right != reported_right){
		reported_left = left;
		reported_right = right;
		CAN_PWMInterrupt();
	}
}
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
  MX_I2C1_Init();
  MX_SPI2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM5_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//  HAL_Delay(100);
//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//  HAL_Delay(100);
//
//  HAL_Delay(1000);
//  CAN_checker = CANSPI_Initialize();
//  can_init_attempts++;
//  HAL_Delay(1000);
//
//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//  HAL_Delay(100);
//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//  HAL_Delay(100);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buf, 2);
  __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE);

  // IMU_RST is low after MX_GPIO_Init: release it (harmless while unwired). The BNO055 itself is
  // configured later by bno_init(), once it has had its ~650 ms boot time.
  HAL_GPIO_WritePin(IMU_RST_GPIO_Port, IMU_RST_Pin, GPIO_PIN_SET);
  if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY)) i2c_bus_recover(); // a slave still holding SDA from before the reset

//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//  HAL_Delay(100);
//  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//  HAL_Delay(100);

  HAL_TIM_Base_Start(&htim1);

  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_4);

  motor_set(TIM_CHANNEL_3, 0, 0);
  motor_set(TIM_CHANNEL_4, 0, 0);

  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
  HAL_Delay(100);
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
  HAL_Delay(100);

  HAL_Delay(1000);
  CAN_checker = CANSPI_Initialize();
  can_init_attempts++;
  HAL_Delay(1000);

  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
  HAL_Delay(100);
  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
  HAL_Delay(100);

  // ~2.4 s since reset by now, well past the BNO055 boot time; keep retrying for up to 1 s more
  bno_ok = bno_init(1000);
  bno_retry_tick = HAL_GetTick();
  {
	  int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf), "BOOT bno_ok=%u can_ok=%u\r\n",
			  bno_ok ? 1u : 0u, CAN_checker ? 1u : 0u);
	  if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)uart_dbg_buf, n, 50); // blocking is fine at boot
  }

  // boot self-test: dir 1, PWM 150 for 2 s, stopped by the right limit switch like any command
  limit_poll();
  motor_set(TIM_CHANNEL_3, 1, 150);
  motor_set(TIM_CHANNEL_4, 1, 150);

  HAL_Delay(2000);

  motor_set(TIM_CHANNEL_3, 0, 0);
  motor_set(TIM_CHANNEL_4, 0, 0);

  HAL_Delay(1000);

  last_bussoff_check_tick = HAL_GetTick();
  last_can_tx_tick = HAL_GetTick();
  last_cmd_tick = HAL_GetTick();
  i2c_seq_tick = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      i2c_poll();
      uart_dbg_poll();

      // Testing phase: comms-loss failsafe (CAN_failed_counter >= CAN_FAIL) disabled.

      if (HAL_GetTick() - last_bussoff_check_tick >= BUSOFF_CHECK_PERIOD_MS){
    	  last_bussoff_check_tick = HAL_GetTick();
    	  if (!CAN_checker || CANSPI_isBussOff()){
    		  CAN_checker = CANSPI_Initialize(); // also retries a failed boot-time init
    		  can_init_attempts++;
    	  }
      }

      if (HAL_GetTick() - last_cmd_tick >= CMD_TTL_MS){
    	  motors_stop(); // no PWM command for either motor -> stop both
      }

//      if (!start_node){
//    	  HAL_Delay(500);
//    	  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//    	  HAL_Delay(100);
//    	  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//    	  HAL_Delay(100);
//    	  while(!CANSPI_Receive(&rx)){}
//    	  if (rx.frame.id == start_node_msg){
//    		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,0);
//    		  HAL_Delay(100);
//    		  HAL_GPIO_WritePin(GPIOC,GPIO_PIN_13,1);
//    		  HAL_Delay(100);
//    		  start_node = true;
//    		  start_node_init = true;
//    		  delay_us(50);
//    	  }
//    	  else if (rx.frame.id == sensor_check_msg){
//    		  CAN_Send_SensorCheck();
//    	  }
//    	  else if (start_node_init){
//    		  start_node = true;
//    	  }
//      }

  	  if (HAL_GetTick() - last_can_tx_tick >= CAN_TX_PERIOD_MS){
  		  last_can_tx_tick += CAN_TX_PERIOD_MS;
  		  if (HAL_GetTick() - last_can_tx_tick >= CAN_TX_PERIOD_MS) last_can_tx_tick = HAL_GetTick(); // resync if we fell behind
  		  CAN_Send_MotorFrame();
  	  }
  	  if (counter==1000){
  		  HAL_GPIO_TogglePin(GPIOC,GPIO_PIN_13);
  		  counter = 0;
  	  }

  	  limit_poll();

  	  HAL_GPIO_WritePin(I2C_debug_GPIO_Port, I2C_debug_Pin, bno_ok ? GPIO_PIN_SET : GPIO_PIN_RESET); // I2C_debug: high = BNO055 up and being read
  	  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, CAN_checker ? GPIO_PIN_SET : GPIO_PIN_RESET); // SPI_debug: high = MCP2515 verified and in normal mode

  	  if (CANSPI_Receive(&rx)){
  		  //getting pwm as 1st dir and 2nd pwm
  	      if (rx.frame.id == exp_pwm_msg){
  	    	  //CAN_failed_counter=0;
  	    	  last_cmd_tick = HAL_GetTick();
  	          motor_set(TIM_CHANNEL_3, rx.frame.data0 ? 1 : 0, rx.frame.data1);
  	      }
  	  	  else if (rx.frame.id == dr_pwm_msg){
  	  		  //CAN_failed_counter=0;
  	  		  last_cmd_tick = HAL_GetTick();
  	          motor_set(TIM_CHANNEL_4, rx.frame.data0 ? 1 : 0, rx.frame.data1);
  	      }
  	  	  else if (rx.frame.id == heartbeat_msg){
  	  		  //CAN_failed_counter=0;
  	  		  heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
  	  		  CAN_Heartbeat();
  	  	  }
  	  	  else if (rx.frame.id == sensor_check_msg){
  	  		  CAN_Send_SensorCheck();
  	  	  }
  	  }

  	  counter++;
  	  //CAN_failed_counter++;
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
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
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
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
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
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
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
  htim5.Init.Prescaler = 575;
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
  // CCR preload off: a compare write (e.g. the limit-switch stop in the EXTI) takes effect at once,
  // not at the end of the current PWM period
  htim5.Instance->CCMR2 &= ~(TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE);

  /* USER CODE END TIM5_Init 2 */
  HAL_TIM_MspPostInit(&htim5);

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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13|SPI_debug_Pin|I2C_debug_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, DIR1_Pin|DIR2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CAN_CS_Pin|IMU_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : PC13 SPI_debug_Pin I2C_debug_Pin */
  GPIO_InitStruct.Pin = GPIO_PIN_13|SPI_debug_Pin|I2C_debug_Pin;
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
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN_CS_Pin IMU_RST_Pin */
  GPIO_InitStruct.Pin = CAN_CS_Pin|IMU_RST_Pin;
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
	// switch pressed (rising edge): zero the PWM of any motor driving into it, at once. Motors
	// moving away are left alone, so release bounce can't stop a motor backing off the switch.
	// Debounce: act on the first edge, ignore that switch's further edges for DEBOUNCE_TIME ms.
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2){
		if (now - last_edge_left < DEBOUNCE_TIME) return;
		last_edge_left = now;
		dir = 0; limit_edges_left++;
	}
	else if (GPIO_Pin == GPIO_PIN_10){
		if (now - last_edge_right < DEBOUNCE_TIME) return;
		last_edge_right = now;
		dir = 1; limit_edges_right++;
	}
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return; // TIM5 not set up yet / bounce, not pressed
	if (cmd_dir_exp == dir && __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_3)){
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
		limit_stops++;
	}
	if (cmd_dir_dr == dir && __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_4)){
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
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
