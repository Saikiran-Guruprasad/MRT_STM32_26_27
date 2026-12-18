/**
  * @file    wrist_peripherals.c
  * @brief   Wrist node application layer: CAN frames (one sensor frame per motor, heartbeat),
  *          PWM command handling and motor control.
  */
#include "wrist_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = left current (PB0), [1] = right current (PB1)

uCAN_MSG tx_motor;
uCAN_MSG tx_heartbeat;
uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_cmd_tick = 0; // time of the last PWM frame
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

uint16_t pwm_msg = MAKE_ARBITRATION_ID(wrist, PWM);
uint16_t motor_left_msg = MAKE_ARBITRATION_ID(wrist, MOTOR_LEFT_SENSORS);
uint16_t motor_right_msg = MAKE_ARBITRATION_ID(wrist, MOTOR_RIGHT_SENSORS);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEATED);

/* Functions -----------------------------------------------------------------*/
// One motor's sensor frame, raw values only, same layout as the wheel nodes:
// data0 = board time (6 bits), no switches on this board, data1 = current, data2-3 = encoder count,
// data4-5 = magnet, data6-7 = rate (this board has no magnet or gyro)
static void send_motor(uint8_t mailbox, uint16_t id, uint8_t time, uint16_t adc, uint16_t enc){
	tx_motor.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_motor.frame.id = id;
	tx_motor.frame.dlc = 8;
	tx_motor.frame.data0 = time;
	tx_motor.frame.data1 = adc >> 4;   // raw current, top 8 of the 12 ADC bits
	tx_motor.frame.data2 = enc & 0xFF;
	tx_motor.frame.data3 = enc >> 8;
	tx_motor.frame.data4 = MAGNET_INVALID & 0xFF;
	tx_motor.frame.data5 = MAGNET_INVALID >> 8;
	tx_motor.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx_motor.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	if (!CANSPI_TransmitMailbox(mailbox, &tx_motor)) tx_drop_count++;
}

// left motor in TXB0, right motor in TXB1
void CAN_Send_Msgs(void){
	uint8_t time = HAL_GetTick() & 0x3F;
	uint16_t enc_left = (uint16_t)__HAL_TIM_GET_COUNTER(&LEFT_QUAD_TIM);
	uint16_t enc_right = (uint16_t)__HAL_TIM_GET_COUNTER(&RIGHT_QUAD_TIM);

	send_motor(CANSPI_TXB0, motor_left_msg, time, adc_buf[0], enc_left);
	send_motor(CANSPI_TXB1, motor_right_msg, time, adc_buf[1], enc_right);
}

void CAN_Heartbeat(void){
	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = 2;
	tx_heartbeat.frame.data0 = heartbeater & 0xFF;        // LSB
	tx_heartbeat.frame.data1 = (heartbeater >> 8) & 0xFF; // MSB
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
}

void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

// TTL expiry: zero both PWMs, leave DIR pins as commanded
void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of one motor (LEFT_PWM_CH with DIR1 PA4, RIGHT_PWM_CH with DIR2 PA5)
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == LEFT_PWM_CH){
		HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	} else {
		HAL_GPIO_WritePin(DIR2_GPIO_Port, DIR2_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	}
	__HAL_TIM_SET_COMPARE(&htim5, channel, pwm);
	__set_PRIMASK(primask);
}

// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. Motor commands first (they get RXB0). Call before CANSPI_Initialize().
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
// order, only the newest valid PWM frame is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_pwm = false;
	uint8_t dir_left = 0, pwm_left = 0, dir_right = 0, pwm_right = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames shorter than the bytes they use are dropped: the missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		// PWM frame: data0 = left dir, data1 = left pwm, data2 = right dir, data3 = right pwm
		if (rx.frame.id == pwm_msg){
			if (rx.frame.dlc != PWM_FRAME_DLC) continue;
			have_pwm = true;
			dir_left = rx.frame.data0 ? 1 : 0;
			pwm_left = rx.frame.data1;
			dir_right = rx.frame.data2 ? 1 : 0;
			pwm_right = rx.frame.data3;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
	}

	if (have_pwm){
		last_cmd_tick = HAL_GetTick();
		motor_set(LEFT_PWM_CH, dir_left, pwm_left);
		motor_set(RIGHT_PWM_CH, dir_right, pwm_right);
	}
}
