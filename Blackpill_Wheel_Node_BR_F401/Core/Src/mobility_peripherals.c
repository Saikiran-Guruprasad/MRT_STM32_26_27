/**
  * @file    mobility_peripherals.c
  * @brief   Wheel node application layer: I2C sensor sequencer (AS5600 + BNO055), CAN frames,
  *          motor control with limit switches, UART debug output.
  */
#include "mobility_peripherals.h"
#include <stdio.h>

/* State ---------------------------------------------------------------------*/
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

volatile uint16_t adc_buf[2]; // written by ADC DMA (circular)

uint16_t enc1_count;
uint16_t enc2_count;
uint32_t vel_time[2] = {0,0};
uint16_t quad_count[2] = {0,0};
uint16_t old_count;
uint16_t enc1_vel;
uint16_t enc2_vel;

uCAN_MSG tx_motor;
uCAN_MSG tx_sensor;
uCAN_MSG tx_sensor_check;

uCAN_MSG tx_heartbeat;
uCAN_MSG tx_pwminterrupt;

uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_cmd_tick = 0; // time of the last EXPLICIT_PWM / DRIVE_PWM frame
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

uint16_t exp_pwm_msg = MAKE_ARBITRATION_ID(BR,EXPLICIT_PWM);
uint16_t dr_pwm_msg = MAKE_ARBITRATION_ID(BR,DRIVE_PWM);
uint16_t motor_msg = MAKE_ARBITRATION_ID(BR, MOTOR_DATA);
uint16_t sensor_msg = MAKE_ARBITRATION_ID(BR, SENSOR_DATA);
uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(BR, SENSORS_CHECK);
uint16_t pwminterrupted_msg = MAKE_ARBITRATION_ID(BR,PWM_INTERRUPT);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(BR, HEARTBEAT);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(BR, HEARTBEATED);

// per-switch tick of the last accepted EXTI edge (uint32_t to match HAL_GetTick)
static volatile uint32_t last_edge_left = 0, last_edge_right = 0;

// Limit switches: PB2 = left (blocks dir 0), PB10 = right (blocks dir 1), HIGH = pressed (switch to 3V3, pull-down).
// Press: the EXTI callback zeroes the PWM of every motor moving into the switch, immediately.
// A PWM command toward a pressed switch is read but applied as 0; away from it runs normally.
// Release is not tracked: the pin is read at each command, so a released switch unblocks itself.
static uint8_t reported_left = 0, reported_right = 0;   // last state sent in PWM_INTERRUPT
// commanded state per motor (explicit = TIM5 CH3 / PA4, drive = TIM5 CH4 / PA5)
static volatile uint8_t cmd_dir_exp = 0, cmd_dir_dr = 0;
// diagnostics for the debugger's Live Expressions: confirmed presses (debounced) and actual blocks applied
volatile uint32_t limit_edges_left = 0, limit_edges_right = 0;
volatile uint32_t limit_stops = 0;

/* Functions -----------------------------------------------------------------*/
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
void i2c_bus_recover(void){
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
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) Error_Handler(); // Init settings survive DeInit; MspInit re-runs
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
void i2c_poll(void){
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
void uart_dbg_poll(void){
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
	enc1_vel = vel(enc1_count);
	enc2_vel = vel(enc2_count);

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

    if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_motor)) tx_drop_count++;   // always TXB0

    tx_sensor.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_sensor.frame.id = sensor_msg;
    tx_sensor.frame.dlc = 4;
	tx_sensor.frame.data0 = angle[1];  //LSB TO MSB (AS5600 sends MSB first)
	tx_sensor.frame.data1 = angle[0];

	tx_sensor.frame.data2 = angvel[0]; //LSB TO MSB
	tx_sensor.frame.data3 = angvel[1];

    if (!CANSPI_TransmitMailbox(CANSPI_TXB1, &tx_sensor)) tx_drop_count++;  // always TXB1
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

void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

void CAN_PWMInterrupt(void){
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
void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of one motor (TIM_CHANNEL_3 = explicit, TIM_CHANNEL_4 = drive), forced to 0 if
// that direction is blocked. Interrupts are off so a switch press can't land between the check
// and the compare write and be overwritten.
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
		cmd_dir_exp = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, dir);
	} else {
		cmd_dir_dr = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, dir); //cehck ts woah it has to be flipped???
	}
	__HAL_TIM_SET_COMPARE(&htim5, channel, dir_blocked(dir) ? 0 : pwm);
	__set_PRIMASK(primask);
}

// telemetry only: report switch state changes over CAN (blocking is done by the EXTI and motor_set)
void limit_poll(void){
	uint8_t left = dir_blocked(0);
	uint8_t right = dir_blocked(1);
	if (left != reported_left || right != reported_right){
		reported_left = left;
		reported_right = right;
		CAN_PWMInterrupt();
	}
}

// boot-time BNO055 bring-up; afterwards i2c_poll retries every BNO_RETRY_MS while it is down
void imu_boot_init(uint32_t timeout_ms){
	bno_ok = bno_init(timeout_ms);
	bno_retry_tick = HAL_GetTick();
}

// start the I2C read period from now (called at the end of boot)
void i2c_seq_sync(void){
	i2c_seq_tick = HAL_GetTick();
}

void uart_dbg_boot(bool can_ok){
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf), "BOOT bno_ok=%u can_ok=%u\r\n",
			bno_ok ? 1u : 0u, can_ok ? 1u : 0u);
	if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)uart_dbg_buf, n, 50); // blocking is fine at boot
}

// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. Motor commands first (they get RXB0). Call before CANSPI_Initialize().
void CAN_ConfigFilters(void){
	const uint16_t ids[] = { exp_pwm_msg, dr_pwm_msg, heartbeat_msg, sensor_check_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// handle one received CAN frame, if any
void CAN_ProcessRx(void){
	if (CANSPI_Receive(&rx)){
		//getting pwm as 1st dir and 2nd pwm
		if (rx.frame.id == exp_pwm_msg){
			last_cmd_tick = HAL_GetTick();
			motor_set(TIM_CHANNEL_3, rx.frame.data0 ? 1 : 0, rx.frame.data1);
		}
		else if (rx.frame.id == dr_pwm_msg){
			last_cmd_tick = HAL_GetTick();
			motor_set(TIM_CHANNEL_4, rx.frame.data0 ? 1 : 0, rx.frame.data1);
		}
		else if (rx.frame.id == heartbeat_msg){
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
	}
}

//obtaining velocity of the quadrature
float vel(uint16_t curr_count){
	vel_time[1] = HAL_GetTick();
	quad_count[1] = curr_count;
	float ans = (int16_t)(curr_count-old_count)/(vel_time[1]-vel_time[0]);
	vel_time[0] = vel_time[1];
	quad_count[0] = quad_count[1];
	return ans;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// switch pressed (rising edge): zero the PWM of any motor driving into it, at once. Motors
	// moving away are left alone, so release bounce can't stop a motor backing off the switch.
	// Debounce: act on the first edge that reads pressed, ignore that switch's further edges for
	// DEBOUNCE_TIME ms. An edge that reads low (contact bounce) must not start the window, or the
	// real press arriving a moment later would be ignored and the motor would not stop.
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2) dir = 0;
	else if (GPIO_Pin == GPIO_PIN_10) dir = 1;
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return; // TIM5 not set up yet / bounce, not pressed
	volatile uint32_t *last_edge = (dir == 0) ? &last_edge_left : &last_edge_right;
	if (now - *last_edge < DEBOUNCE_TIME) return;
	*last_edge = now;
	if (dir == 0) limit_edges_left++; else limit_edges_right++;
	if (cmd_dir_exp == dir && __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_3)){
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
		limit_stops++;
	}
	if (cmd_dir_dr == dir && __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_4)){
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
		limit_stops++;
	}
}
