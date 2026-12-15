/**
  * @file    lb_peripherals.c
  * @brief   Link base (LB) node application layer: CAN frames (quad + current telemetry,
  *          heartbeat, limit switches), PWM command handling, motor control and the
  *          limit-switch interrupt.
  */
#include "lb_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = current (PB0), [1] = PB1 (not sent)

uint16_t enc_count; // TIM3, the motor's only encoder

uCAN_MSG tx_quad_curr;
uCAN_MSG tx_heartbeat;
uCAN_MSG tx_pwminterrupt;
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
static uint8_t reported_dir0 = 0, reported_dir1 = 0; // last limit-switch state sent in PWM_INTERRUPT

uint16_t pwm_msg = MAKE_ARBITRATION_ID(lb, PWM);
uint16_t quad_msg = MAKE_ARBITRATION_ID(lb, QUAD_DATA);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(lb, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(lb, HEARTBEATED);
uint16_t pwminterrupted_msg = MAKE_ARBITRATION_ID(lb, PWM_INTERRUPT);

// Velocity (disabled for now)
//int16_t rpm_act = 0;                 // signed RPM, updated every RPM_PERIOD_MS
//static uint16_t enc_last = 0;
//static uint32_t last_rpm_tick = 0;

/* CAN frames ----------------------------------------------------------------*/
void CAN_Send_QuadFrame(void){
	enc_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

	tx_quad_curr.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_quad_curr.frame.id = quad_msg;
	tx_quad_curr.frame.dlc = 4;

	tx_quad_curr.frame.data0 = enc_count & 0xFF;
	tx_quad_curr.frame.data1 = (enc_count >> 8) & 0xFF; //encoder
//	tx_quad_curr.frame.data0 = rpm_act & 0xFF;
//	tx_quad_curr.frame.data1 = (rpm_act >> 8) & 0xFF; //encoder as RPM

	tx_quad_curr.frame.data2 = adc_buf[0] & 0xFF;
	tx_quad_curr.frame.data3 = (adc_buf[0] >> 8) & 0xFF; //current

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

// data0 = switch PB2 (stops dir 0), data1 = switch PB10 (stops dir 1), 1 = pressed
void CAN_PWMInterrupt(void){
	tx_pwminterrupt.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_pwminterrupt.frame.id = pwminterrupted_msg;
	tx_pwminterrupt.frame.dlc = 2;
	tx_pwminterrupt.frame.data0 = reported_dir0;
	tx_pwminterrupt.frame.data1 = reported_dir1;
	if (!CANSPI_Transmit(&tx_pwminterrupt)) tx_drop_count++;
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

// telemetry only: report switch state changes over CAN (blocking itself is done by the EXTI and motor_set)
void limit_poll(void){
	uint8_t at_dir0 = dir_blocked(0);
	uint8_t at_dir1 = dir_blocked(1);
	if (at_dir0 != reported_dir0 || at_dir1 != reported_dir1){
		reported_dir0 = at_dir0;
		reported_dir1 = at_dir1;
		CAN_PWMInterrupt();
	}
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

// Live RPM: signed count delta over real elapsed ms (disabled for now; also re-enable the
// defines in lb_peripherals.h, the state above and the call in main.c)
//void quad_rpm_update(void){
//	uint32_t now = HAL_GetTick();
//	if (now - last_rpm_tick < RPM_PERIOD_MS) return;
//	uint16_t c = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
//	int32_t d = (int16_t)(c - enc_last);                      // TIM3: 16-bit wrap
//	int32_t dms = (int32_t)(now - last_rpm_tick);
//	rpm_act = (int16_t)(d * 60000 / (CPR_ENC * dms));
//	enc_last = c;
//	last_rpm_tick = now;
//}
