/**
  * @file    wrist_peripherals.c
  * @brief   Wrist node application layer: CAN frames (quad + current telemetry, heartbeat),
  *          PWM command handling and motor control.
  */
#include "wrist_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = curr 1 (PB0), [1] = curr 2 (PB1)

uint16_t enc1_count; // TIM3, motor 1 (OUTA1/OUTB1)
uint16_t enc2_count; // TIM2, motor 2 (OUTA2/OUTB2)

uCAN_MSG tx_quad_curr;
uCAN_MSG tx_heartbeat;
uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_cmd_tick = 0; // time of the last PWM frame
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

uint16_t pwm_msg = MAKE_ARBITRATION_ID(wrist, PWM);
uint16_t quad_msg = MAKE_ARBITRATION_ID(wrist, QUAD_DATA);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(wrist, HEARTBEATED);

// Velocity (disabled for now)
//int16_t rpm_act[2] = {0,0};          // signed RPM, updated every RPM_PERIOD_MS
//static uint16_t enc_last[2] = {0,0};
//static uint32_t last_rpm_tick = 0;

/* Functions -----------------------------------------------------------------*/
void CAN_Send_QuadFrame(void){
	enc1_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	enc2_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

	tx_quad_curr.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_quad_curr.frame.id = quad_msg;
	tx_quad_curr.frame.dlc = 8;

	tx_quad_curr.frame.data0 = enc1_count & 0xFF;
	tx_quad_curr.frame.data1 = (enc1_count >> 8) & 0xFF; //encoder 1
//	tx_quad_curr.frame.data0 = rpm_act[0] & 0xFF;
//	tx_quad_curr.frame.data1 = (rpm_act[0] >> 8) & 0xFF; //encoder 1 as RPM

	tx_quad_curr.frame.data2 = enc2_count & 0xFF;
	tx_quad_curr.frame.data3 = (enc2_count >> 8) & 0xFF; //encoder 2
//	tx_quad_curr.frame.data2 = rpm_act[1] & 0xFF;
//	tx_quad_curr.frame.data3 = (rpm_act[1] >> 8) & 0xFF; //encoder 2 as RPM

	tx_quad_curr.frame.data4 = adc_buf[0] & 0xFF;
	tx_quad_curr.frame.data5 = (adc_buf[0] >> 8) & 0xFF; //current 1

	tx_quad_curr.frame.data6 = adc_buf[1] & 0xFF;
	tx_quad_curr.frame.data7 = (adc_buf[1] >> 8) & 0xFF; //current 2

	tx_quad_curr.frame.data6 = adc_buf[1] & 0xFF;
	tx_quad_curr.frame.data7 = (adc_buf[1] >> 8) & 0xFF; //current 2

	if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_quad_curr)) tx_drop_count++; // always TXB0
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

// set dir + PWM of one motor (TIM_CHANNEL_3 = motor 1 / DIR1 PA4, TIM_CHANNEL_4 = motor 2 / DIR2 PA5)
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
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
	uint8_t dir1 = 0, pwm1 = 0, dir2 = 0, pwm2 = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames shorter than the bytes they use are dropped: the missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		// PWM frame: data0 = dir 1, data1 = pwm 1, data2 = dir 2, data3 = pwm 2
		if (rx.frame.id == pwm_msg){
			if (rx.frame.dlc != PWM_FRAME_DLC) continue;
			have_pwm = true;
			dir1 = rx.frame.data0 ? 1 : 0;
			pwm1 = rx.frame.data1;
			dir2 = rx.frame.data2 ? 1 : 0;
			pwm2 = rx.frame.data3;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
	}

	if (have_pwm){
		last_cmd_tick = HAL_GetTick();
		motor_set(TIM_CHANNEL_3, dir1, pwm1);
		motor_set(TIM_CHANNEL_4, dir2, pwm2);
	}
}

// Live RPM: signed count delta over real elapsed ms (disabled for now; also re-enable the
// defines in wrist_peripherals.h, the state above and the call in main.c)
//void quad_rpm_update(void){
//	uint32_t now = HAL_GetTick();
//	if (now - last_rpm_tick < RPM_PERIOD_MS) return;
//	uint16_t c1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
//	uint16_t c2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
//	int32_t d1 = (int16_t)(c1 - enc_last[0]);
//	int32_t d2 = (int16_t)(c2 - enc_last[1]);
//	int32_t dms = (int32_t)(now - last_rpm_tick);
//	rpm_act[0] = (int16_t)(d1 * 60000 / (CPR * dms));
//	rpm_act[1] = (int16_t)(d2 * 60000 / (CPR * dms));
//	enc_last[0] = c1;
//	enc_last[1] = c2;
//	last_rpm_tick = now;
//}
