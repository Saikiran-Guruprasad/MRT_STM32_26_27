/**
  * @file    mobility_peripherals.c
  * @brief   Wheel node application layer: I2C sensor sequencer (AS5600 + BNO055), CAN frames,
  *          motor control with limit switches, UART debug output.
  */
#include "mobility_peripherals.h"
#include <stdio.h>
#include <math.h>
#include <string.h>  // memcpy: TUNE_EKF float32 unpack

/* State ---------------------------------------------------------------------*/
// the sequence is stepped from the main loop (i2c_poll); the DMA callbacks only raise these flags
static I2C_SeqState i2c_state = I2C_IDLE;
static bool i2c_in_flight = false; // a DMA read for i2c_state has been started and not yet finished
static volatile bool i2c_step_done = false, i2c_step_err = false;
static uint32_t i2c_step_tick = 0, i2c_seq_tick = 0, bno_retry_tick = 0;
uint8_t status_as, status_bn;
uint8_t angle[2], angvel[2];
uint8_t angvel_yz[4];  // gyro Y, Z (LSB first)
uint8_t accel[6];      // accelerometer X, Y, Z (LSB first)

uint8_t status_as_buf, status_bn_buf;
uint8_t angle_buf[2], angvel_buf[2];
uint8_t angvel_yz_buf[4], accel_buf[6];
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

// drive wheel velocity (CAN_Send_Sensors): TIM2 count and tick at the previous send
static uint16_t drive_prev_count = 0;
static uint32_t drive_prev_tick = 0;
static bool drive_prev_valid = false;
volatile int16_t drive_omega_mrad_s = 0;

uCAN_MSG tx_sensors;
uCAN_MSG tx_sensor_check;

uCAN_MSG tx_heartbeat;
uCAN_MSG tx_pwminterrupt;

uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
volatile uint32_t last_motors_tick = 0;   // time of the last accepted MOTORS frame
volatile bool motors_timed_out = true;    // no MOTORS frame yet after boot
static uint8_t last_seq = 0;              // sequence of the last applied MOTORS frame (0 = none yet)
static uint32_t first_reply_tick = 0;     // first heartbeat reply after boot (0 = none yet)
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

uint16_t motors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTORS_TYPE);
uint16_t sensors_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSORS_TYPE);
uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSORS_CHECK);
uint16_t pwminterrupted_msg = MAKE_ARBITRATION_ID(NODE_ID, LIMIT_TYPE);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_TYPE);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_REPLY_TYPE);
uint16_t zero_cal_msg = MAKE_ARBITRATION_ID(NODE_ID, ZERO_CAL);
uint16_t tune_ekf_msg = MAKE_ARBITRATION_ID(NODE_ID, TUNE_EKF);

/* EKF state. Two independent scalar updates (mag -> theta, gyro -> omega, quad -> theta) instead of
 * one joint update: H has a single nonzero entry per measurement, and each sensor is fused the
 * moment its own I2C read completes. Everything runs from the main loop only (no ISR access). */
volatile float ekf_theta = 0.0f, ekf_omega = 0.0f;
volatile float ekf_P11 = EKF_P_INIT, ekf_P12 = 0.0f, ekf_P22 = EKF_P_INIT;
volatile uint32_t ekf_mag_zero_offset = 0;
static uint32_t ekf_last_predict_tick = 0;
// ekf_update_quad() stall guard
static uint16_t quad_stall_last_raw = 0;
static uint32_t quad_stall_since_tick = 0;
static bool quad_stall_seen_first = false;
// raw (unfused) selected gyro axis, telemetry only; updated even when ekf_gyro_trust is false
volatile float raw_gyro_counts_per_s = 0.0f;
volatile uint8_t gyro_axis_select = 0;  // 0 = X, the axis this firmware always used
volatile float ekf_gyro_accel_alpha = EKF_GYRO_ACCEL_ALPHA_DEFAULT;
// fuse_gyro_accel_rate(): previous accelerometer tilt, for its numerical derivative
volatile float accel_tilt_prev = 0.0f;
volatile bool accel_tilt_prev_valid = false;
volatile uint32_t gyro_accel_last_tick = 0;
volatile float fused_imu_rate_counts_per_s = 0.0f;
volatile float accel_axis_a_raw = 0.0f, accel_axis_b_raw = 0.0f;
// runtime Q/R, seeded in ekf_init(), overridable via TUNE_EKF
volatile float ekf_q_theta, ekf_q_omega, ekf_r_mag, ekf_r_gyro, ekf_r_quad;
volatile bool ekf_quad_fusion_enabled = false;  // set by ekf_init()
volatile int32_t ekf_quad_zero_offset = 0;
volatile bool ekf_quad_stalled = false;
// per-sensor trust (TUNE_EKF 5/6): false skips that update entirely (R = 0 would mean the opposite)
volatile bool ekf_mag_trust = true, ekf_gyro_trust = true;

// per-switch tick of the last accepted EXTI edge (uint32_t to match HAL_GetTick)
static volatile uint32_t last_edge_left = 0, last_edge_right = 0;

// Limit switches (steering end stops): PB2 = left (blocks dir 0), PB10 = right (blocks dir 1),
// HIGH = pressed (switch to 3V3, pull-down). They act on the STEERING motor (TIM5 CH3) only;
// the drive motor is never blocked by them.
// Press: the EXTI callback zeroes the steering PWM if it is moving into the switch, immediately.
// A steering command toward a pressed switch is read but applied as 0; away from it runs normally.
// Release is not tracked: the pin is read at each command, so a released switch unblocks itself.
static uint8_t reported_left = 0, reported_right = 0;   // last state sent in the LIMIT frame
// commanded steering direction (explicit = TIM5 CH3; its DIR pin is PA5 in motor_set)
static volatile uint8_t cmd_dir_exp = 0;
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
	// Init settings survive DeInit; MspInit re-runs. A failure here must not reach Error_Handler
	// at run time: count it and let the sequencer retry (steps fail, next round recovers again).
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) i2c_err_count++;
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
		case I2C_BNO_GYRO_YZ:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, GYR_DATA_YZ, I2C_MEMADD_SIZE_8BIT, angvel_yz_buf, 4);
		case I2C_BNO_ACCEL:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, ACC_DATA, I2C_MEMADD_SIZE_8BIT, accel_buf, 6);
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
			// EKF mag update only with the magnet detected (STATUS bit5 MD): a successful I2C read
			// of a sensor without its magnet must not drag the filter around
			if (status_as & 0x20){
				ekf_update_mag(((uint16_t)(angle[0] & 0x0F) << 8) | angle[1]);
			}
			i2c_state = bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
			break;
		case I2C_BNO_STATUS:
			i2c_state = I2C_BNO_ANGVEL;
			break;
		case I2C_BNO_ANGVEL:
			angvel[0] = angvel_buf[0];
			angvel[1] = angvel_buf[1];
			i2c_state = I2C_BNO_GYRO_YZ;
			break;
		case I2C_BNO_GYRO_YZ:
			angvel_yz[0] = angvel_yz_buf[0];
			angvel_yz[1] = angvel_yz_buf[1];
			angvel_yz[2] = angvel_yz_buf[2];
			angvel_yz[3] = angvel_yz_buf[3];
			i2c_state = I2C_BNO_ACCEL;
			break;
		case I2C_BNO_ACCEL:
			status_bn = status_bn_buf;
			for (int i = 0; i < 6; i++) accel[i] = accel_buf[i];
			if (status_bn == 5){ // fusion running
				// selected gyro axis, 16 LSB = 1 dps, converted to AS5600 counts/s
				int16_t gyro_raw_arr[3] = {
					(int16_t)(angvel[0] | (angvel[1] << 8)),
					(int16_t)(angvel_yz[0] | (angvel_yz[1] << 8)),
					(int16_t)(angvel_yz[2] | (angvel_yz[3] << 8)),
				};
				uint8_t axis = (gyro_axis_select <= 2) ? gyro_axis_select : 0;
				float g_dps = (float)gyro_raw_arr[axis] * 0.0625f;
				float g_counts_per_s = g_dps * (EKF_COUNTS_PER_REV / 360.0f);
				raw_gyro_counts_per_s = g_counts_per_s;

				uint32_t now_ms = HAL_GetTick();
				float dt_fuse = (gyro_accel_last_tick == 0) ? 0.0f
				                : (now_ms - gyro_accel_last_tick) / 1000.0f;
				gyro_accel_last_tick = now_ms;
				float fused_rate = fuse_gyro_accel_rate(g_counts_per_s, dt_fuse);
				fused_imu_rate_counts_per_s = fused_rate;

				ekf_update_gyro(fused_rate);
			}
			i2c_state = I2C_IDLE;
			break;
		default:
			i2c_state = I2C_IDLE;
			break;
	}
}

// IMU and AS5600 values as text on USART1. Example:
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

// Drive wheel angular velocity in milli-rad/s from the TIM2 count change since the previous call.
// (int16_t) of the uint16 difference keeps a counter wrap (0 <-> 65535) a small signed step.
static int16_t drive_omega_update(void){
	uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	uint32_t now = HAL_GetTick();
	float mrad_s = 0.0f;
	if (drive_prev_valid && now != drive_prev_tick){
		int16_t dcount = (int16_t)(uint16_t)(cnt - drive_prev_count);
		float dt_s = (now - drive_prev_tick) / 1000.0f;
		mrad_s = (INVERT_DRIVE_ENCODER ? -1.0f : 1.0f) * (float)dcount / DRIVE_COUNTS_PER_WHEEL_REV
		         * 6.283185307f / dt_s * 1000.0f;
	}
	drive_prev_count = cnt;
	drive_prev_tick = now;
	drive_prev_valid = true;
	if (mrad_s > 32767.0f) mrad_s = 32767.0f;
	if (mrad_s < -32768.0f) mrad_s = -32768.0f;
	return (int16_t)(mrad_s >= 0.0f ? mrad_s + 0.5f : mrad_s - 0.5f);
}

// angle in rad wrapped to -pi..pi
static float wrap_pi(float a){
	while (a > 3.14159265f) a -= 6.283185307f;
	while (a < -3.14159265f) a += 6.283185307f;
	return a;
}

// float -> int16 field, rounded; clamped to +-32767 so a large value never reads as SENSOR_INVALID
static int16_t to_field(float v){
	if (v > 32767.0f) v = 32767.0f;
	if (v < -32767.0f) v = -32767.0f;
	return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

// EKF steering angle (AS5600 counts 0..4096) -> rad, sign INVERT_STEER_SENSOR (+ = left), minus
// STEER_ZERO (the angle read with the wheel straight) -> 0.0001 rad, -pi..pi
static int16_t steer_angle_e4_rad(void){
	float a = wrap_pi(ekf_theta * (6.283185307f / EKF_COUNTS_PER_REV));
	if (INVERT_STEER_SENSOR) a = -a;
	a = wrap_pi(a - (float)STEER_ZERO);
	return to_field(a * 10000.0f);
}

// motor current in 0.01 A: A = (reading - offset) * scale; scale 0 = not calibrated -> invalid
static int16_t current_e2_amp(uint16_t raw, float offset, float scale){
	if (scale == 0.0f) return SENSOR_INVALID;
	return to_field(((float)raw - offset) * scale * 100.0f);
}

// SENSORS (the only periodic frame, layout in the header) -> TXB0 mailbox:
// a newer frame replaces one that was never ACKed.
void CAN_Send_Sensors(void){
	int16_t omega = drive_omega_update();
	drive_omega_mrad_s = omega;
	// raw ADC: adc_buf[1] = drive, adc_buf[0] = steering motor current
	int16_t i_drive = current_e2_amp(adc_buf[1], (float)DRIVE_CURRENT_OFFSET, (float)DRIVE_CURRENT_SCALE);
	int16_t i_steer = current_e2_amp(adc_buf[0], (float)STEER_CURRENT_OFFSET, (float)STEER_CURRENT_SCALE);
	// the angle is only meaningful while the AS5600 answers and sees its magnet (STATUS bit5 MD)
	int16_t angle = (as_ok && (status_as & 0x20)) ? steer_angle_e4_rad() : SENSOR_INVALID;

	tx_sensors.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensors.frame.id = sensors_msg;
	tx_sensors.frame.dlc = 8;
	tx_sensors.frame.data0 = (uint16_t)i_drive & 0xFF;
	tx_sensors.frame.data1 = ((uint16_t)i_drive >> 8) & 0xFF; // drive current, 0.01 A
	tx_sensors.frame.data2 = (uint16_t)i_steer & 0xFF;
	tx_sensors.frame.data3 = ((uint16_t)i_steer >> 8) & 0xFF; // steer current, 0.01 A
	tx_sensors.frame.data4 = (uint16_t)omega & 0xFF;
	tx_sensors.frame.data5 = ((uint16_t)omega >> 8) & 0xFF;   // drive velocity, 0.001 rad/s
	tx_sensors.frame.data6 = (uint16_t)angle & 0xFF;
	tx_sensors.frame.data7 = ((uint16_t)angle >> 8) & 0xFF;   // steering angle, 0.0001 rad
	if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_sensors)) tx_drop_count++;
}

// I2C_debug LED condition: IMU running, AS5600 answering (as_ok is cleared on a failed read) and
// its magnet detected (STATUS bit5 MD; status_as is zeroed on a failed read) - i.e. both sensors
// the EKF depends on are delivering usable data
bool i2c_sensors_ok(void){
	return bno_ok && as_ok && (status_as & 0x20);
}

/* EKF ------------------------------------------------------------------------*/
// shortest signed (a - b) on the circular [0, EKF_COUNTS_PER_REV) domain
static float ekf_wrap_diff(float a, float b){
	float d = fmodf(a - b, EKF_COUNTS_PER_REV);
	if (d > EKF_COUNTS_PER_REV / 2.0f) d -= EKF_COUNTS_PER_REV;
	if (d < -EKF_COUNTS_PER_REV / 2.0f) d += EKF_COUNTS_PER_REV;
	return d;
}

static float ekf_wrap(float a){
	float d = fmodf(a, EKF_COUNTS_PER_REV);
	if (d < 0.0f) d += EKF_COUNTS_PER_REV;
	return d;
}

void ekf_init(void){
	ekf_theta = 0.0f;
	ekf_omega = 0.0f;
	ekf_P11 = EKF_P_INIT;
	ekf_P12 = 0.0f;
	ekf_P22 = EKF_P_INIT;
	ekf_mag_zero_offset = 0;
	ekf_last_predict_tick = HAL_GetTick();

	ekf_q_theta = EKF_Q_THETA_DEFAULT;
	ekf_q_omega = EKF_Q_OMEGA_DEFAULT;
	ekf_r_mag = EKF_R_MAG_DEFAULT;
	ekf_r_gyro = EKF_R_GYRO_DEFAULT;
	ekf_r_quad = EKF_R_QUAD_DEFAULT;
	ekf_quad_fusion_enabled = true;  // EKF_QUAD_COUNTS_PER_REV is a measured value
	ekf_quad_zero_offset = 0;
	ekf_mag_trust = true;
	ekf_gyro_trust = true;

	gyro_axis_select = 0;
	ekf_gyro_accel_alpha = EKF_GYRO_ACCEL_ALPHA_DEFAULT;
	accel_tilt_prev = 0.0f;
	accel_tilt_prev_valid = false;
	gyro_accel_last_tick = 0;
}

// every main-loop pass: propagate with the real elapsed time (clamped)
void ekf_predict(void){
	uint32_t now = HAL_GetTick();
	float dt = (now - ekf_last_predict_tick) / 1000.0f;
	ekf_last_predict_tick = now;
	if (dt <= 0.0f) return;
	if (dt > EKF_PREDICT_DT_MAX_S) dt = EKF_PREDICT_DT_MAX_S;

	float a = 1.0f - dt / EKF_T_MOTOR;
	float theta_pred = ekf_wrap(ekf_theta + ekf_omega * dt);
	float omega_pred = ekf_omega * a;

	float P11 = ekf_P11, P12 = ekf_P12, P22 = ekf_P22;
	ekf_P11 = P11 + 2.0f * dt * P12 + dt * dt * P22 + ekf_q_theta;
	ekf_P12 = a * (P12 + dt * P22);
	ekf_P22 = a * a * P22 + ekf_q_omega;

	ekf_theta = theta_pred;
	ekf_omega = omega_pred;
}

// scalar update, H = [1, 0]; raw_angle_12bit is before zero-offset correction
void ekf_update_mag(uint16_t raw_angle_12bit){
	if (!ekf_mag_trust) return;
	float mag = ekf_wrap((float)raw_angle_12bit - (float)ekf_mag_zero_offset);
	float y = ekf_wrap_diff(mag, ekf_theta);
	float S = ekf_P11 + ekf_r_mag;
	float K1 = ekf_P11 / S;
	float K2 = ekf_P12 / S;

	float P11 = ekf_P11, P12 = ekf_P12;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = P11 - K1 * P11;
	ekf_P12 = P12 - K1 * P12;
	ekf_P22 = ekf_P22 - K2 * P12;
}

// scalar update, H = [0, 1]; input already in counts/s
void ekf_update_gyro(float raw_omega_counts_per_sec){
	if (!ekf_gyro_trust) return;
	float y = raw_omega_counts_per_sec - ekf_omega;
	float S = ekf_P22 + ekf_r_gyro;
	float K1 = ekf_P12 / S;
	float K2 = ekf_P22 / S;

	float P12 = ekf_P12, P22 = ekf_P22;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = ekf_P11 - K1 * P12;
	ekf_P12 = P12 - K2 * P12;
	ekf_P22 = P22 - K2 * P22;
}

// scalar update, H = [1, 0], from the steering motor's TIM3 quadrature counter (relative encoder,
// zeroed by ZERO_CAL). Stall guard: a counter that hasn't moved for EKF_QUAD_STALL_TIMEOUT_MS
// (frozen / disconnected encoder) is skipped instead of dragging theta back to a stale value.
void ekf_update_quad(uint16_t raw_quad_count){
	if (!ekf_quad_fusion_enabled) return;

	uint32_t now = HAL_GetTick();
	if (!quad_stall_seen_first || raw_quad_count != quad_stall_last_raw){
		quad_stall_last_raw = raw_quad_count;
		quad_stall_since_tick = now;
		quad_stall_seen_first = true;
		ekf_quad_stalled = false;
	} else if (now - quad_stall_since_tick >= EKF_QUAD_STALL_TIMEOUT_MS){
		ekf_quad_stalled = true;
		return;
	}

	// signed 16-bit difference: TIM3 is a 16-bit counter, so stepping back past 0 reads 65535;
	// a plain int32 subtraction would turn that -1 into +65535 ticks (a large false angle jump).
	// Valid for +-32767 ticks = +-2 steering revolutions from the zero point.
	float ticks = (float)(int16_t)(uint16_t)(raw_quad_count - (uint16_t)ekf_quad_zero_offset);
	float quad_angle = ekf_wrap(ticks * (EKF_COUNTS_PER_REV / EKF_QUAD_COUNTS_PER_REV));
	float y = ekf_wrap_diff(quad_angle, ekf_theta);
	float S = ekf_P11 + ekf_r_quad;
	float K1 = ekf_P11 / S;
	float K2 = ekf_P12 / S;

	float P11 = ekf_P11, P12 = ekf_P12;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = P11 - K1 * P11;
	ekf_P12 = P12 - K1 * P12;
	ekf_P22 = ekf_P22 - K2 * P12;
}

// TUNE_EKF: runtime parameter override (see the index list at TUNE_EKF in the header);
// unknown indices and non-finite values are ignored (a NaN Q/R would poison the filter for good);
// Q/R must be >= 0 (a negative R can make S = P + R zero -> division by zero), alpha in [0, 1]
void ekf_tune(uint8_t param_index, float new_value){
	if (!isfinite(new_value)) return;
	if (param_index <= 4 && new_value < 0.0f) return;
	if (param_index == 9 && (new_value < 0.0f || new_value > 1.0f)) return;
	switch (param_index){
	case 0: ekf_q_theta = new_value; break;
	case 1: ekf_q_omega = new_value; break;
	case 2: ekf_r_mag = new_value; break;
	case 3: ekf_r_gyro = new_value; break;
	case 4: ekf_r_quad = new_value; break;
	case 5: ekf_mag_trust = (new_value != 0.0f); break;
	case 6: ekf_gyro_trust = (new_value != 0.0f); break;
	case 7: ekf_quad_fusion_enabled = (new_value != 0.0f); break;
	case 8: if (new_value >= 0.0f && new_value <= 2.0f) gyro_axis_select = (uint8_t)new_value; break;
	case 9: ekf_gyro_accel_alpha = new_value; break;
	default: break;
	}
}

// Gyro/accelerometer complementary filter in the rate domain:
// omega = alpha * gyro + (1 - alpha) * d/dt(atan2 tilt of the two axes perpendicular to the gyro axis).
// Caveat: if the selected gyro axis is vertical, gravity never moves in the other two axes, the
// accel term is noise and alpha should stay ~1.0. Called once per I2C round from i2c_poll().
float fuse_gyro_accel_rate(float gyro_raw_counts_per_s, float dt_s){
	int16_t ax = (int16_t)(accel[0] | (accel[1] << 8));
	int16_t ay = (int16_t)(accel[2] | (accel[3] << 8));
	int16_t az = (int16_t)(accel[4] | (accel[5] << 8));

	float a0, a1;
	switch (gyro_axis_select){
	case 0:  a0 = (float)ay; a1 = (float)az; break;  // gyro X -> accel Y, Z
	case 1:  a0 = (float)az; a1 = (float)ax; break;  // gyro Y -> accel Z, X
	default: a0 = (float)ax; a1 = (float)ay; break;  // gyro Z -> accel X, Y
	}
	accel_axis_a_raw = a0;
	accel_axis_b_raw = a1;

	float tilt_counts = atan2f(a1, a0) * (EKF_COUNTS_PER_REV / 6.283185307f);

	float accel_rate = 0.0f;
	if (accel_tilt_prev_valid && dt_s > 0.0f){
		float diff = tilt_counts - accel_tilt_prev;
		if (diff > EKF_COUNTS_PER_REV / 2.0f) diff -= EKF_COUNTS_PER_REV;
		if (diff < -EKF_COUNTS_PER_REV / 2.0f) diff += EKF_COUNTS_PER_REV;
		accel_rate = diff / dt_s;
	}
	accel_tilt_prev = tilt_counts;
	accel_tilt_prev_valid = true;

	float alpha = ekf_gyro_accel_alpha;
	return alpha * gyro_raw_counts_per_s + (1.0f - alpha) * accel_rate;
}

// ZERO_CAL: current AS5600 angle and TIM3 count become zero, filter state reset to match
void ekf_zero_calibrate(void){
	ekf_mag_zero_offset = ((angle[0] & 0x0F) << 8) | angle[1];
	ekf_quad_zero_offset = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	ekf_theta = 0.0f;
	ekf_omega = 0.0f;
	ekf_P11 = EKF_P_INIT;
	ekf_P12 = 0.0f;
	ekf_P22 = EKF_P_INIT;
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

// reported (ROS) left / right switch: LIMIT_SWAP exchanges the two inputs. Reporting only; the
// blocking in motor_set / EXTI still uses the pins directly.
static uint8_t limit_left(void){ return dir_blocked(LIMIT_SWAP ? 1 : 0); }
static uint8_t limit_right(void){ return dir_blocked(LIMIT_SWAP ? 0 : 1); }

// heartbeat_reply, DLC 8:
//   data0-1 : uint16 LE sum of the request bytes
//   data2   : state (STATE_BIT_*): restarted (boot until RESTARTED_HOLD_MS after the first reply),
//             limit_left, limit_right, motors_timed_out
//   data3   : PROTOCOL_VERSION   data4-5 : CONFIG_HASH (LE)
//   data6   : last applied MOTORS sequence (0 = none since boot)   data7 : overflows (not counted, 0)
void CAN_Heartbeat(void){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;
	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
	if (limit_left()) state |= 1u << STATE_BIT_LIMIT_LEFT;
	if (limit_right()) state |= 1u << STATE_BIT_LIMIT_RIGHT;
	if (motors_timed_out) state |= 1u << STATE_BIT_MOTORS_TIMED_OUT;

	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = 8;
	tx_heartbeat.frame.data0 = heartbeater & 0xFF;        // LSB
	tx_heartbeat.frame.data1 = (heartbeater >> 8) & 0xFF; // MSB
	tx_heartbeat.frame.data2 = state;
	tx_heartbeat.frame.data3 = PROTOCOL_VERSION;
	tx_heartbeat.frame.data4 = CONFIG_HASH & 0xFF;
	tx_heartbeat.frame.data5 = (CONFIG_HASH >> 8) & 0xFF;
	tx_heartbeat.frame.data6 = last_seq;
	tx_heartbeat.frame.data7 = 0;
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
}

// zero both PWMs (CAN re-init), leave DIR pins and cmd_dir_exp as commanded
void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

// TTL expiry of one motor: zero that PWM only
void motor_stop_channel(uint32_t channel){
	__HAL_TIM_SET_COMPARE(&htim5, channel, 0); // single word write, no race with the EXTI
}

// set dir + PWM of one motor (TIM_CHANNEL_3 = explicit/steering, TIM_CHANNEL_4 = drive). Steering
// is forced to 0 if its direction runs into a pressed limit switch; drive is never blocked.
// Interrupts are off so a switch press can't land between the check and the compare write.
// DIR pairing (CH3 -> PA5, CH4 -> PA4) is as on the working boards; confirm on the bench.
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
		cmd_dir_exp = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, dir);
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, dir_blocked(dir) ? 0 : pwm);
	} else {
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, dir);
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, pwm);
	}
	__set_PRIMASK(primask);
}

// telemetry only: report switch state changes over CAN (blocking is done by the EXTI and motor_set)
void limit_poll(void){
	uint8_t left = limit_left();
	uint8_t right = limit_right();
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
	// RXF0/1 (RXB0) = MOTORS + HEARTBEAT, RXF2..4 (RXB1) = the rest (the unused RXF5 repeats the last id)
	const uint16_t ids[] = { motors_msg, heartbeat_msg, sensor_check_msg, zero_cal_msg, tune_ekf_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// discard whatever the MCP2515 already holds (frames received during the boot delays or before a re-init)
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++){
		(void)CANSPI_Receive(&rx);
	}
}

// contract duty (+-MOTORS_RAW_MAX) -> TIM5 compare 0..255 (ARR 255): full command = full duty
static uint16_t duty_to_compare(int16_t v){
	uint32_t a = (uint32_t)(v < 0 ? -(int32_t)v : v);
	return (uint16_t)((a * 255u + MOTORS_RAW_MAX / 2) / MOTORS_RAW_MAX);
}

// contract sign (drive + = forward, steer + = left) -> DIR pin level; invert from board_config.h
// (INVERT_DRIVE_MOTOR / INVERT_STEER_MOTOR: true = a positive duty sets the DIR pin low)
static uint8_t duty_to_dir(int16_t v, int invert){
	uint8_t dir = (v > 0) ? 1 : 0;
	return invert ? (uint8_t)(dir ^ 1) : dir;
}

// apply one accepted MOTORS frame (seq 0 = safe frame: both motors 0)
static void motors_apply(int16_t drive, int16_t steer, uint8_t seq){
	if (seq == 0){
		drive = 0;
		steer = 0;
	} else {
		last_seq = seq;
	}
	// the safe frame also refreshes the timer: it is a live "stop" from the Pi
	last_motors_tick = HAL_GetTick();
	motors_timed_out = false;
	motor_set(TIM_CHANNEL_4, duty_to_dir(drive, INVERT_DRIVE_MOTOR), duty_to_compare(drive));
	motor_set(TIM_CHANNEL_3, duty_to_dir(steer, INVERT_STEER_MOTOR), duty_to_compare(steer)); // limit switches still block
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeat / sensor check / EKF frames are
// handled in arrival order, only the newest valid MOTORS frame is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_motors = false;
	int16_t m_drive = 0, m_steer = 0;
	uint8_t m_seq = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames shorter than the bytes they use are dropped: the missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		if (rx.frame.id == motors_msg){
			if (rx.frame.dlc != 5) continue;
			int16_t d = (int16_t)(rx.frame.data0 | (rx.frame.data1 << 8));
			int16_t s = (int16_t)(rx.frame.data2 | (rx.frame.data3 << 8));
			if (d > MOTORS_RAW_MAX || d < -MOTORS_RAW_MAX ||
			    s > MOTORS_RAW_MAX || s < -MOTORS_RAW_MAX) continue; // out of range: ignore
			have_motors = true;
			m_drive = d;
			m_steer = s;
			m_seq = rx.frame.data4;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
		else if (rx.frame.id == zero_cal_msg){
			// only with a live AS5600 reading and its magnet detected, or the zero would be garbage
			if (as_ok && (status_as & 0x20)) ekf_zero_calibrate();
		}
		else if (rx.frame.id == tune_ekf_msg && rx.frame.dlc >= 5){
			uint8_t value_bytes[4] = { rx.frame.data1, rx.frame.data2, rx.frame.data3, rx.frame.data4 };
			float new_value;
			memcpy(&new_value, value_bytes, sizeof(new_value));
			ekf_tune(rx.frame.data0, new_value);
		}
	}

	if (have_motors) motors_apply(m_drive, m_steer, m_seq);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// switch pressed (rising edge): zero the steering PWM if it is driving into it, at once. Steering
	// moving away is left alone, so release bounce can't stop it backing off the switch. The drive
	// motor is not affected by the steering end stops.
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
}
