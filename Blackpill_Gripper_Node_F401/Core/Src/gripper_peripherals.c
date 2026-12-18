/**
  * @file    gripper_peripherals.c
  * @brief   Gripper node application layer: CAN frames (command, sensor frames, heartbeat),
  *          motor and servo control.
  */
#include "gripper_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = current 1 (PB0), [1] = current 2 (PB1)

static TIM_HandleTypeDef htim9; // servo, not in the .ioc: set up in servo_init()

static uCAN_MSG tx_sensors;
static uCAN_MSG tx_heartbeat;
static uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_cmd_tick = 0; // time of the last valid command frame
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

static const uint16_t pwm_msg = MAKE_ARBITRATION_ID(gripper, PWM);
static const uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(gripper, HEARTBEAT);
static const uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(gripper, HEARTBEATED);
static const uint16_t sensors_1_msg = MAKE_ARBITRATION_ID(gripper, SENSORS_1);
static const uint16_t sensors_2_msg = MAKE_ARBITRATION_ID(gripper, SENSORS_2);

/* CAN TX --------------------------------------------------------------------*/
// One sensor frame, raw values only, same layout as the wheel nodes:
// data0 = board time (6 bits), no switches on this board, data1 = current, data2-3 = encoder count,
// data4-5 = magnet, data6-7 = rate (this board has no magnet or gyro)
static void send_sensors(uint8_t mailbox, uint16_t id, uint8_t time, uint16_t adc, uint16_t enc){
	tx_sensors.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensors.frame.id = id;
	tx_sensors.frame.dlc = 8;
	tx_sensors.frame.data0 = time;
	tx_sensors.frame.data1 = adc >> 4;   // raw current, top 8 of the 12 ADC bits
	tx_sensors.frame.data2 = enc & 0xFF;
	tx_sensors.frame.data3 = enc >> 8;
	tx_sensors.frame.data4 = MAGNET_INVALID & 0xFF;
	tx_sensors.frame.data5 = MAGNET_INVALID >> 8;
	tx_sensors.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx_sensors.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	if (!CANSPI_TransmitMailbox(mailbox, &tx_sensors)) tx_drop_count++;
}

// type 12 in TXB0, type 13 in TXB1
void CAN_Send_Msgs(void){
	uint8_t time = HAL_GetTick() & 0x3F;
	uint16_t enc_1 = (uint16_t)__HAL_TIM_GET_COUNTER(&QUAD_TIM_1);
	uint16_t enc_2 = (uint16_t)__HAL_TIM_GET_COUNTER(&QUAD_TIM_2);

	send_sensors(CANSPI_TXB0, sensors_1_msg, time, adc_buf[0], enc_1);
	send_sensors(CANSPI_TXB1, sensors_2_msg, time, adc_buf[1], enc_2);
}

void CAN_Heartbeat(void){
	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = 2;
	tx_heartbeat.frame.data0 = heartbeater & 0xFF;        // LSB
	tx_heartbeat.frame.data1 = (heartbeater >> 8) & 0xFF; // MSB
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
}

/* CAN RX --------------------------------------------------------------------*/
// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. The command first (it gets RXB0). Call before CANSPI_Initialize().
void CAN_ConfigFilters(void){
	const uint16_t ids[] = { pwm_msg, heartbeat_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// discard whatever the MCP2515 already holds (frames received during the boot delays)
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++){
		(void)CANSPI_Receive(&rx);
	}
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeats are answered in arrival
// order, only the newest valid command is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_cmd = false;
	uint8_t dir = 0, pwm = 0, servo = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames with the wrong length are dropped: missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		if (rx.frame.id == pwm_msg){
			if (rx.frame.dlc != PWM_FRAME_DLC) continue;
			have_cmd = true;
			dir = rx.frame.data0 ? 1 : 0;
			pwm = rx.frame.data1;
			servo = rx.frame.data2;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
	}

	if (have_cmd){
		last_cmd_tick = HAL_GetTick();
		motor_set(dir, pwm);
		servo_set(servo);
	}
}

/* Motor ---------------------------------------------------------------------*/
// TTL expiry: zero the PWM, leave the DIR pin as commanded
void motor_stop(void){
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
}

// set dir + PWM of the motor. TIM5 counts to 255, so the CAN byte is the compare value.
void motor_set(uint8_t dir, uint8_t pwm){
	HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, pwm);
}

/* Servo ---------------------------------------------------------------------*/
// TIM9 CH2 on PA3 (AF3): 72 MHz / 72 = 1 us per tick, 50 Hz. Call after MX_TIM5_Init(), so it
// takes PA3 over from TIM5 CH4. No pulse until the first command.
void servo_init(void){
	TIM_OC_InitTypeDef sConfigOC = {0};
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	__HAL_RCC_TIM9_CLK_ENABLE();

	htim9.Instance = TIM9;
	htim9.Init.Prescaler = 71;
	htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim9.Init.Period = SERVO_PERIOD_US - 1;
	htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_PWM_Init(&htim9) != HAL_OK) Error_Handler();

	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, SERVO_PWM_CH) != HAL_OK) Error_Handler();

	GPIO_InitStruct.Pin = GPIO_PIN_3;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF3_TIM9;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	if (HAL_TIM_PWM_Start(&htim9, SERVO_PWM_CH) != HAL_OK) Error_Handler();
}

// position 0-255 -> pulse SERVO_MIN_US..SERVO_MAX_US
void servo_set(uint8_t position){
	uint32_t pulse_us = SERVO_MIN_US + (uint32_t)position * (SERVO_MAX_US - SERVO_MIN_US) / 255;
	__HAL_TIM_SET_COMPARE(&htim9, SERVO_PWM_CH, pulse_us);
}

/* Misc ----------------------------------------------------------------------*/
void delay_us(uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}
