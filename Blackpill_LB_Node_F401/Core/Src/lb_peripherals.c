/**
  * @file    lb_peripherals.c
  * @brief   Link base (LB) node application layer: CAN frames (motor sensor frame,
  *          heartbeat), PWM command handling, motor control and the
  *          limit-switch interrupt.
  */
#include "lb_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = current (PB0), [1] = PB1 (not sent)

uCAN_MSG tx_motor1;
uCAN_MSG tx_heartbeat;
uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_cmd_tick = 0; // time of the last PWM frame
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

static volatile uint8_t dir_cmd = 0; // last commanded direction (read by the EXTI callback)

/* Limit switches: PB2 stops direction 0, PB10 stops direction 1 */
static volatile uint32_t last_edge_dir0 = 0, last_edge_dir1 = 0;
static volatile uint32_t limit_edges_dir0 = 0, limit_edges_dir1 = 0;
static volatile uint32_t limit_stops = 0;

uint16_t pwm_msg = MAKE_ARBITRATION_ID(lb, PWM);
uint16_t motor1_msg = MAKE_ARBITRATION_ID(lb, MOTOR1_SENSORS);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(lb, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(lb, HEARTBEATED);

/* CAN frames ----------------------------------------------------------------*/
// Motor sensor frame, raw values only, same layout as the wheel nodes:
// data0 = board time (6 bits) + switches (bit 6 = PB2, bit 7 = PB10), data1 = current,
// data2-3 = encoder count, data4-5 = magnet, data6-7 = rate (this board has no magnet or gyro)
void CAN_Send_Msgs(void){
	uint16_t enc = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

	tx_motor1.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_motor1.frame.id = motor1_msg;
	tx_motor1.frame.dlc = 8;
	tx_motor1.frame.data0 = (HAL_GetTick() & 0x3F) | (dir_blocked(0) << 6) | (dir_blocked(1) << 7);
	tx_motor1.frame.data1 = adc_buf[0] >> 4;   // raw current, top 8 of the 12 ADC bits
	tx_motor1.frame.data2 = enc & 0xFF;
	tx_motor1.frame.data3 = enc >> 8;
	tx_motor1.frame.data4 = MAGNET_INVALID & 0xFF;
	tx_motor1.frame.data5 = MAGNET_INVALID >> 8;
	tx_motor1.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx_motor1.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_motor1)) tx_drop_count++;   // always TXB0
}

void CAN_Heartbeat(void){
	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = 2;
	tx_heartbeat.frame.data0 = heartbeater & 0xFF;        // LSB
	tx_heartbeat.frame.data1 = (heartbeater >> 8) & 0xFF; // MSB
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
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
	uint8_t dir = 0, pwm = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames shorter than the bytes they use are dropped: the missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		// PWM frame: data0 = dir, data1 = pwm (any further bytes are ignored)
		if (rx.frame.id == pwm_msg){
			if (rx.frame.dlc < PWM_FRAME_MIN_DLC) continue;
			have_pwm = true;
			dir = rx.frame.data0 ? 1 : 0;
			pwm = rx.frame.data1;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
	}

	if (have_pwm){
		last_cmd_tick = HAL_GetTick();
		motor_set(dir, pwm);
	}
}

/* Motor and limit switches --------------------------------------------------*/
void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

// Both switches limit the one motor, each in one direction:
// PB2 blocks direction 0, PB10 blocks direction 1. The other direction stays free,
// so the motor can always back off a pressed switch.
uint8_t dir_blocked(uint8_t dir){
	if (dir == 0)
		return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET;
	else
		return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET;
}

// TTL expiry: zero the PWM, leave the DIR pin as commanded
void motor_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of the motor (TIM5 CH3 / DIR1 PA4); PWM forced to 0 while driving into a pressed switch
void motor_set(uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	dir_cmd = dir;
	HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, dir_blocked(dir) ? 0 : pwm);
	__set_PRIMASK(primask);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// Both switches limit the one motor: PB2 the end of direction 0, PB10 the end of direction 1.
	// On a pressed edge, zero the PWM when the motor is driving into that switch.
	// Debounce: act on the first edge that reads pressed, ignore that switch's further edges for
	// DEBOUNCE_TIME ms. An edge that reads low (contact bounce) must not start the window.
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2) dir = 0;
	else if (GPIO_Pin == GPIO_PIN_10) dir = 1;
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return; // TIM5 not set up yet / bounce, not pressed
	volatile uint32_t *last_edge = (dir == 0) ? &last_edge_dir0 : &last_edge_dir1;
	if (now - *last_edge < DEBOUNCE_TIME) return;
	*last_edge = now;
	if (dir == 0) limit_edges_dir0++; else limit_edges_dir1++;
	if (dir_cmd == dir && __HAL_TIM_GET_COMPARE(&htim5, MOTOR_PWM_CH)){
		__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
		limit_stops++;
	}
}
