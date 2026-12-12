/**
  * @file    mobility_peripherals.c
  * @brief   Wheel node application layer: I2C sensor sequencer (AS5600 + BNO055), CAN frames,
  *          motor control with limit switches, UART debug output.
  */
#include "mobility_peripherals.h"
#include "calib_flash.h"  // NEW (autocal_kf_test_F411_now) - see cal_poll()
#include <stdio.h>
#include <math.h>
#include <string.h>  // memcpy - TUNE_EKF's float32 unpack, see CAN_ProcessRx()

/* State ---------------------------------------------------------------------*/
// the sequence is stepped from the main loop (i2c_poll); the DMA callbacks only raise these flags
static I2C_SeqState i2c_state = I2C_IDLE;
static bool i2c_in_flight = false; // a DMA read for i2c_state has been started and not yet finished
static volatile bool i2c_step_done = false, i2c_step_err = false;
static uint32_t i2c_step_tick = 0, i2c_seq_tick = 0, bno_retry_tick = 0;
uint8_t status_as, status_bn;
uint8_t angle[2], angvel[2];
// NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
// gyro Y,Z (2 bytes each, LSB-first, same convention as angvel) and the
// raw (non-fused) 3-axis accelerometer (2 bytes each, LSB-first).
uint8_t angvel_yz[4];
uint8_t accel[6];

uint8_t status_as_buf, status_bn_buf;
uint8_t angle_buf[2], angvel_buf[2];
uint8_t angvel_yz_buf[4], accel_buf[6];  // NEW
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

// NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
// these used to be initialized directly from the compile-time FL
// constant. Now plain declarations - recompute_arbitration_ids()
// (below) sets them all from the RUNTIME current_node_id instead,
// called once at boot and again on every SET_WHEEL_ID command.
uint16_t exp_pwm_msg;
uint16_t dr_pwm_msg;
uint16_t motor_msg;
uint16_t sensor_msg;
uint16_t sensor_check_msg;
uint16_t pwminterrupted_msg;
uint16_t heartbeat_msg;
uint16_t heartbeated_msg;
uint16_t fused_data_msg;
uint16_t zero_cal_msg;
uint16_t tune_ekf_msg;
uint16_t set_wheel_id_msg;  // NEW
uint16_t imu_diag_msg;      // NEW
uint16_t calib_status_msg;  // NEW (autocal_kf_test_F411_now)
uint16_t harmonics_sweep_ctrl_msg;  // NEW (autocal_kf_test_F411_now, 2026-12-09)

// NEW: "a terminal command to change FL to FR, BR etc." - see
// SET_WHEEL_ID's own comment in the header for the full design.
volatile uint8_t current_node_id = FL;

void recompute_arbitration_ids(void){
	exp_pwm_msg = MAKE_ARBITRATION_ID(current_node_id, EXPLICIT_PWM);
	dr_pwm_msg = MAKE_ARBITRATION_ID(current_node_id, DRIVE_PWM);
	motor_msg = MAKE_ARBITRATION_ID(current_node_id, MOTOR_DATA);
	sensor_msg = MAKE_ARBITRATION_ID(current_node_id, SENSOR_DATA);
	sensor_check_msg = MAKE_ARBITRATION_ID(current_node_id, SENSORS_CHECK);
	pwminterrupted_msg = MAKE_ARBITRATION_ID(current_node_id, PWM_INTERRUPT);
	heartbeat_msg = MAKE_ARBITRATION_ID(current_node_id, HEARTBEAT);
	heartbeated_msg = MAKE_ARBITRATION_ID(current_node_id, HEARTBEATED);
	fused_data_msg = MAKE_ARBITRATION_ID(current_node_id, FUSED_DATA);
	zero_cal_msg = MAKE_ARBITRATION_ID(current_node_id, ZERO_CAL);
	tune_ekf_msg = MAKE_ARBITRATION_ID(current_node_id, TUNE_EKF);
	set_wheel_id_msg = MAKE_ARBITRATION_ID(current_node_id, SET_WHEEL_ID);
	imu_diag_msg = MAKE_ARBITRATION_ID(current_node_id, IMU_DIAG);
	calib_status_msg = MAKE_ARBITRATION_ID(current_node_id, CALIB_STATUS);  // NEW (autocal_kf_test_F411_now)
	harmonics_sweep_ctrl_msg = MAKE_ARBITRATION_ID(current_node_id, HARMONICS_SWEEP_CTRL);  // NEW (2026-12-09)
}

uCAN_MSG tx_fused;
uCAN_MSG tx_imu_diag;  // NEW - see IMU_DIAG's own comment / CAN_Send_ImuDiag()
uCAN_MSG tx_calib_status;  // NEW (autocal_kf_test_F411_now) - see CAN_Send_CalibStatus()

/* EKF state - see mobility_peripherals.h's EKF_* defines for the (ported,
 * not yet experimentally tuned) constants, and track.md for the tuning
 * procedure. 2 states (theta, omega), fused from 2 measurements (AS5600
 * mag -> theta, BNO055 gyro -> omega) via two independent SCALAR Kalman
 * updates (not a joint 2-row update) - correct because H has exactly one
 * nonzero entry per measurement here (mag only ever informs theta, gyro
 * only ever informs omega), and convenient because it processes each
 * sensor the moment IT becomes ready rather than waiting to pair them up
 * - a direct fit for two sensors that complete their I2C reads at
 * different times in the same i2c_poll() round. */
volatile float ekf_theta = 0.0f, ekf_omega = 0.0f;
volatile float ekf_P11 = EKF_P_INIT, ekf_P12 = 0.0f, ekf_P22 = EKF_P_INIT;
volatile uint32_t ekf_mag_zero_offset = 0;
static uint32_t ekf_last_predict_tick = 0;
// NEW (2026-12-07): ekf_update_quad()'s own stall-guard state - see its own comment.
static uint16_t quad_stall_last_raw = 0;
static uint32_t quad_stall_since_tick = 0;
static bool quad_stall_seen_first = false;
/* NEW (2026-12-05, wheel_node_test_kf): the RAW (pre-fusion) gyro
 * reading, cached here so CAN_Send_FusedData() can telemeter it
 * alongside the fused estimate - for a KF-only test rig, seeing the
 * raw measurement next to the filtered one (same units, same cadence)
 * is the entire point. Updated unconditionally in i2c_poll() (even
 * when ekf_gyro_trust is false and ekf_update_gyro() itself skips the
 * fusion step) - this is diagnostic telemetry, not a filter input. */
volatile float raw_gyro_counts_per_s = 0.0f;

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * which BNO055 gyro axis (0=X,1=Y,2=Z) feeds the steering axis's own
 * angular rate - see TUNE_EKF index 8 and fuse_gyro_accel_rate()
 * below. Default 0 (X) matches this firmware's ORIGINAL, unmodified
 * behavior (ANG_VEL=GYR_DATA_X was always the only axis read before
 * this change). */
volatile uint8_t gyro_axis_select = 0;
// gyro/accelerometer complementary filter weight - see fuse_gyro_accel_rate()'s own comment.
volatile float ekf_gyro_accel_alpha = EKF_GYRO_ACCEL_ALPHA_DEFAULT;
// state for fuse_gyro_accel_rate()'s own numerical differentiation of the accelerometer-derived tilt angle.
volatile float accel_tilt_prev = 0.0f;
volatile bool accel_tilt_prev_valid = false;
volatile uint32_t gyro_accel_last_tick = 0;
// NEW: the gyro+accel complementary-filtered rate that ACTUALLY feeds
// ekf_update_gyro() (raw_gyro_counts_per_s above stays the raw,
// unfused, diagnostic value it always was).
volatile float fused_imu_rate_counts_per_s = 0.0f;
// NEW: the two accelerometer axes used for the tilt computation, cached for IMU_DIAG telemetry.
volatile float accel_axis_a_raw = 0.0f, accel_axis_b_raw = 0.0f;

/* NEW (2026-12-04): runtime-tunable Q/R, seeded from the _DEFAULT
 * defines in ekf_init(), overridable live via TUNE_EKF (see ekf_tune()
 * and CAN_ProcessRx() below) without a reflash. */
volatile float ekf_q_theta, ekf_q_omega, ekf_r_mag, ekf_r_gyro, ekf_r_quad;
/* NEW (2026-12-04): quad (TIM3 quadrature) as a third scalar update -
 * ON by default since 2026-12-06, see EKF_QUAD_COUNTS_PER_REV's
 * comment in the header for the measured gear-ratio-derived CPR this
 * relies on. This initializer is overwritten by ekf_init() at boot
 * either way - see its own assignment there for the actual default. */
volatile bool ekf_quad_fusion_enabled = false;
volatile int32_t ekf_quad_zero_offset = 0;
/* NEW (2026-12-07): set by ekf_update_quad() itself when the raw TIM3
 * counter hasn't moved for EKF_QUAD_STALL_TIMEOUT_MS - diagnostic only
 * (Live Expressions), see that function's own comment for why this
 * exists (found via a frozen encoder caused by a GPIO_NOPULL bug on
 * this board's TIM2/TIM3 input pins - see track.md). */
volatile bool ekf_quad_stalled = false;
// NEW (2026-12-05): per-sensor trust-to-zero (see ekf_tune() indices
// 5/6/7) - true (trusted) by default; see ekf_update_mag()/
// ekf_update_gyro()'s own comments for why this skips the update
// entirely rather than setting R to 0.
volatile bool ekf_mag_trust = true, ekf_gyro_trust = true;

/* NEW (autocal_kf_test_F411_now): autonomous boot-time calibration -
 * see cal_poll()'s own comment further down for the full design.
 * cal_live_coeffs/cal_live_coeffs_valid are declared here (rather than
 * down with the rest of cal_poll()'s own state) because
 * ekf_update_mag() - defined BELOW, before cal_poll() - needs them;
 * everything else cal_poll() itself needs lives in one block right
 * before it, further down this file. */
volatile CalState cal_state = CAL_IDLE;
volatile CalFailReason cal_fail_reason = CAL_FAIL_NONE;
volatile float cal_last_rmse = 0.0f;
volatile float cal_last_coverage = 0.0f;
static float cal_live_coeffs[CAL_NUM_COEFFS] = {0};
static bool cal_live_coeffs_valid = false;

/* NEW (autocal_kf_test_F411_now): true once this boot knows a real zero
 * reference (either a flash warm start or a ZERO_CAL received this
 * session) - gates cal_harmonics_sweep_start() below, see
 * CAL_FAIL_NOT_ZEROED. Declared up here (rather than right before
 * ekf_zero_calibrate()) because ekf_tune() - ALSO further up this file -
 * needs it too, see below. */
static bool cal_have_zero = false;

// NEW (2026-12-10, later) - set by ekf_tune() (indices 0-4 only) when a Q/R value changes;
// cleared once cal_poll() actually flushes it to flash after CAL_TUNE_FLASH_DEBOUNCE_MS of
// quiet - see cal_save_flash_record() and TUNE_EKF's own comment in the header.
static bool tune_flash_dirty = false;
static uint32_t tune_flash_dirty_tick = 0;

/* NEW (2026-12-10, later) - builds AND saves the COMPLETE current CalibFlashRecord from live
 * state, in one place, shared by ekf_zero_calibrate()/cal_harmonics_sweep_stop()/cal_poll()'s
 * debounced TUNE_EKF flush - so all three persisted facts (zero, harmonics, EKF Q/R tuning)
 * always travel together in a single record, and never get read-modify-written from flash
 * itself (the live globals below ARE the source of truth at all times, whether set earlier this
 * boot or already warm-started from flash earlier this same boot). Callers must only call this
 * once cal_have_zero is true - a record written before a real zero exists would make the NEXT
 * boot treat mag_zero_offset's default (0) as if it were a real calibrated zero. */
static void cal_save_flash_record(void){
	CalibFlashRecord rec = {0};
	rec.mag_zero_offset = ekf_mag_zero_offset;
	rec.quad_zero_offset = 0;  // irrelevant - re-derived fresh every boot, see calib_flash.h
	rec.harmonics_valid = cal_live_coeffs_valid ? 1u : 0u;
	if (cal_live_coeffs_valid) memcpy(rec.coeffs, cal_live_coeffs, sizeof(rec.coeffs));
	rec.fit_rmse = cal_live_coeffs_valid ? cal_last_rmse : 0.0f;
	rec.domain_coverage = cal_live_coeffs_valid ? cal_last_coverage : 0.0f;
	rec.ekf_q_theta = ekf_q_theta;
	rec.ekf_q_omega = ekf_q_omega;
	rec.ekf_r_mag = ekf_r_mag;
	rec.ekf_r_gyro = ekf_r_gyro;
	rec.ekf_r_quad = ekf_r_quad;
	calib_flash_save(&rec);  // best-effort - THIS boot's live EKF state is already correct either way
}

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
		// NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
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
			// EKF mag update, gated on AS5600's own MD (magnet detected,
			// bit5) flag - a disconnected/misaligned sensor must not be
			// allowed to corrupt the filter just because the I2C
			// transaction itself succeeded.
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
			// NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
			// chain into the 2 new reads (gyro Y,Z then accel X,Y,Z)
			// instead of finishing here - the gyro/accel fusion update now
			// happens at I2C_BNO_ACCEL, once all 3 gyro axes + 3 accel axes
			// are available (see fuse_gyro_accel_rate()'s own comment).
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
			accel[0] = accel_buf[0];
			accel[1] = accel_buf[1];
			accel[2] = accel_buf[2];
			accel[3] = accel_buf[3];
			accel[4] = accel_buf[4];
			accel[5] = accel_buf[5];
			if (status_bn == 5){
				// NEW: pick the SELECTED gyro axis (was always X/angvel[]
				// before - see gyro_axis_select's own comment), then fuse
				// it with the accelerometer before feeding the EKF - see
				// fuse_gyro_accel_rate()'s own comment for the full math
				// and its physical caveat. GYR_DATA_*: 16-bit signed, LSB
				// first, 16 LSB = 1 dps (same decode as uart_dbg_poll's `gx`).
				int16_t gyro_raw_arr[3] = {
					(int16_t)(angvel[0] | (angvel[1] << 8)),
					(int16_t)(angvel_yz[0] | (angvel_yz[1] << 8)),
					(int16_t)(angvel_yz[2] | (angvel_yz[3] << 8)),
				};
				int16_t gx_raw = gyro_raw_arr[gyro_axis_select];
				float gx_dps = (float)gx_raw * 0.0625f;
				float gx_counts_per_s = gx_dps * (EKF_COUNTS_PER_REV / 360.0f);
				raw_gyro_counts_per_s = gx_counts_per_s;  // diagnostic telemetry, unfused

				uint32_t now_ms = HAL_GetTick();
				float dt_fuse = (gyro_accel_last_tick == 0) ? 0.0f
				                : (now_ms - gyro_accel_last_tick) / 1000.0f;
				gyro_accel_last_tick = now_ms;
				float fused_rate = fuse_gyro_accel_rate(gx_counts_per_s, dt_fuse);
				fused_imu_rate_counts_per_s = fused_rate;  // diagnostic

				ekf_update_gyro(fused_rate);
			}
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

    if (!CANSPI_Transmit(&tx_motor)) tx_drop_count++;

    // NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
    // a settling delay between back-to-back transmits on the SAME
    // MCP2515 TX buffer - without it, the second CANSPI_Transmit()
    // below can be issued before the controller has actually finished
    // clearing/arming from the first, silently dropping or corrupting
    // the sensor frame.
    delay_us(1000);

    // BUG FIX (found 2026-12-03, see track.md "3 serious bugs"): angle[0]/
    // angle[1] are the AS5600's raw REGISTER bytes (0x0E holds bits 11:8
    // in its low nibble, 0x0F holds bits 7:0) - sending them directly, in
    // EITHER byte order, is NOT a valid little-endian int16 of the real
    // 12-bit value. The rpi5-side bridge (mobility_can.py, NOT modified -
    // see track.md for why) decodes this field as
    // `int.from_bytes(data[0:2], byteorder='little', signed=True)`,
    // expecting exactly that. Fix: reconstruct the real 12-bit value once,
    // then pack IT as a clean little-endian int16 - always non-negative
    // (0-4095), so `signed=True` on the receiving end is harmless.
    uint16_t mag_raw12 = ((uint16_t)(angle[0] & 0x0F) << 8) | angle[1];

    tx_sensor.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
    tx_sensor.frame.id = sensor_msg;
    tx_sensor.frame.dlc = 4;
	tx_sensor.frame.data0 = mag_raw12 & 0xFF;
	tx_sensor.frame.data1 = (mag_raw12 >> 8) & 0xFF;

	tx_sensor.frame.data2 = angvel[0]; //LSB TO MSB
	tx_sensor.frame.data3 = angvel[1];

    if (!CANSPI_Transmit(&tx_sensor)) tx_drop_count++;
}

/* Shortest signed (a - b) on the circular [0, EKF_COUNTS_PER_REV) domain -
 * the float analogue of explicit_steer.py's wrap_count_diff(), needed so
 * the mag update's innovation doesn't blow up across the 0/4095 wrap
 * (the steering axis's own ~30deg dead zone between its two limit
 * switches never crosses this wrap point, but the AS5600's reading
 * space still wraps there regardless). */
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

/* NEW (autocal_kf_test_F411_now): evaluates the fitted harmonic-bias
 * model - same shape as calibration/harmonics_bias.py's predict_bias(),
 * just in raw AS5600-count units instead of degrees (a factory-fit
 * YAML's coefficients would need `coeff_counts = coeff_deg *
 * EKF_COUNTS_PER_REV/360.0f` before loading here - not implemented,
 * see track.md). theta is deliberately indexed by the RAW reading
 * (matches harmonics_bias.py's own convention, "matches how it will
 * be evaluated later") - see cal_poll()'s own comment for how the
 * coefficients themselves get fit on-chip. */
static float cal_eval_bias_with_coeffs(float raw_angle_counts, const float coeffs[CAL_NUM_COEFFS]){
	float theta_rad = raw_angle_counts * (6.283185307f / EKF_COUNTS_PER_REV);
	return coeffs[0]
	     + coeffs[1] * cosf(theta_rad)        + coeffs[2] * sinf(theta_rad)
	     + coeffs[3] * cosf(2.0f * theta_rad) + coeffs[4] * sinf(2.0f * theta_rad);
}

// 0.0f (a clean no-op) until a fit exists - very first boot, mid-sweep, or a failed calibration.
static float cal_current_bias(float raw_angle_counts){
	if (!cal_live_coeffs_valid) return 0.0f;
	return cal_eval_bias_with_coeffs(raw_angle_counts, cal_live_coeffs);
}

void ekf_init(void){
	ekf_theta = 0.0f;
	ekf_omega = 0.0f;
	ekf_P11 = EKF_P_INIT;
	ekf_P12 = 0.0f;
	ekf_P22 = EKF_P_INIT;
	ekf_mag_zero_offset = 0;
	ekf_last_predict_tick = HAL_GetTick();
	// NEW (2026-12-04): seed the runtime-tunable Q/R from their _DEFAULT
	// values - TUNE_EKF can override any of these afterward, see ekf_tune().
	ekf_q_theta = EKF_Q_THETA_DEFAULT;
	ekf_q_omega = EKF_Q_OMEGA_DEFAULT;
	ekf_r_mag = EKF_R_MAG_DEFAULT;
	ekf_r_gyro = EKF_R_GYRO_DEFAULT;
	ekf_r_quad = EKF_R_QUAD_DEFAULT;
	ekf_quad_fusion_enabled = true;  // ON - EKF_QUAD_COUNTS_PER_REV is now a measured value, see its own comment
	ekf_quad_zero_offset = 0;
	ekf_mag_trust = true;
	ekf_gyro_trust = true;
	// NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
	gyro_axis_select = 0;             // X axis - this firmware's original behavior
	ekf_gyro_accel_alpha = EKF_GYRO_ACCEL_ALPHA_DEFAULT;
	accel_tilt_prev = 0.0f;
	accel_tilt_prev_valid = false;
	gyro_accel_last_tick = 0;
}

/* Call every main-loop iteration (predict is cheap and unconditional,
 * same "predict every tick regardless of new data" rule
 * ExplicitController.step() uses on the rpi5 today). Uses the ACTUAL
 * measured elapsed time since the last call, not a fixed nominal dt -
 * the rpi5-side equivalent of this (fixed dt baked into F/Q at
 * construction) was flagged as a cheap, not-yet-done robustness
 * improvement in mobility_kf_notes.md; doing it this way here from the
 * start costs nothing extra on a bare-metal main loop with no fixed
 * scheduler tick. */
void ekf_predict(void){
	uint32_t now = HAL_GetTick();
	float dt = (now - ekf_last_predict_tick) / 1000.0f;
	ekf_last_predict_tick = now;
	if (dt <= 0.0f) return;              // clock hasn't advanced - nothing to do
	if (dt > EKF_PREDICT_DT_MAX_S) dt = EKF_PREDICT_DT_MAX_S;  // guard: treat a long gap as a stall, not real time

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

/* Scalar Kalman update, H=[1,0] (this measurement only ever informs
 * theta directly) - mirrors ExplicitController.update()'s mag row, but
 * as a standalone scalar update since mag and gyro arrive at different
 * times here, not packed into one simultaneous z vector like the rpi5
 * EKF's today. raw_angle_12bit is BEFORE zero-offset correction - that
 * happens here, the same insertion point rover_mobility's mag_offsets
 * uses (see mobility_node.py's can_receive()). */
void ekf_update_mag(uint16_t raw_angle_12bit){
	// NEW (2026-12-05): trust-to-zero - a clean no-op skip, NOT setting
	// R to 0 (which would mean "infinitely trust", the OPPOSITE of
	// "zero confidence" - see explicit_steer.py's own `update()`
	// docstring for why production zeroes H's ROW instead; skipping the
	// update entirely has the same effect, exactly like a forced-zero
	// H row would, without touching ekf_r_mag at all).
	if (!ekf_mag_trust) return;
	// NEW (autocal_kf_test_F411_now): harmonics-bias correction, applied
	// to the RAW reading BEFORE the zero-offset subtraction (matching
	// calibration/harmonics_bias.py's apply_correction()'s own
	// ordering: `corrected = wrap(raw - predict_bias(raw))`) - see
	// cal_current_bias()'s own comment.
	float corrected_raw = ekf_wrap((float)raw_angle_12bit - cal_current_bias((float)raw_angle_12bit));
	float mag = ekf_wrap(corrected_raw - (float)ekf_mag_zero_offset);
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

/* Scalar Kalman update, H=[0,1] (this measurement only ever informs
 * omega directly) - mirrors ExplicitController.update()'s imu row.
 * raw_omega_counts_per_sec is already unit-converted by the caller (see
 * i2c_poll()'s I2C_BNO_ANGVEL case) - this function only does the
 * filtering, not the sensor's native-unit conversion. */
void ekf_update_gyro(float raw_omega_counts_per_sec){
	// NEW (2026-12-05): same trust-to-zero skip as ekf_update_mag().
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

/* NEW (2026-12-04): scalar Kalman update, H=[1,0] (same shape as mag -
 * this measurement only ever informs theta directly) for the steering
 * motor's own TIM3 quadrature encoder (`enc1_count`/raw_quad_count).
 * No-op (returns immediately) unless ekf_quad_fusion_enabled is true -
 * ON by default since 2026-12-06, now that EKF_QUAD_COUNTS_PER_REV is
 * a measured value (28 CPR * 19.2:1 internal gearbox * 30:1 external
 * gear = 16128) rather than a guess - see that define's own comment in
 * the header.
 *
 * raw_quad_count is the TIM3 free-running 16-bit counter's raw value,
 * BEFORE zero-offset correction - ekf_quad_zero_offset (set the same
 * moment as ekf_mag_zero_offset, in ekf_zero_calibrate() below) is this
 * function's own zero reference, since quad is a RELATIVE encoder (no
 * absolute meaning without one). The cast to int32_t before subtracting
 * avoids uint16_t wraparound from turning a small negative difference
 * into a huge positive one.
 *
 * NEW (2026-12-07): stall guard - this is called every main-loop
 * iteration (see main.c), far more often than mag's I2C-gated ~2Hz, so
 * a FROZEN raw_quad_count (found: a GPIO_NOPULL bug on this board's
 * TIM2/TIM3 input pins left the open-collector encoder signal floating,
 * so TIM3 never saw edges and its counter never moved even with the
 * wheel physically turning - see track.md) doesn't just fail to help,
 * it aggressively and repeatedly drags theta back toward that frozen,
 * wrong reference on every single loop, overpowering the real
 * gyro-driven prediction entirely. If raw_quad_count hasn't changed for
 * EKF_QUAD_STALL_TIMEOUT_MS, skip the update instead of fusing it -
 * fails safe against THIS bug (now fixed) and any future one with the
 * same symptom (a disconnected/broken encoder on some other board). */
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

	float ticks = (float)((int32_t)raw_quad_count - ekf_quad_zero_offset);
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

/* NEW (2026-12-04): runtime Q/R override - see TUNE_EKF's comment in
 * the header and CAN_ProcessRx() below for the CAN-side dispatch.
 * Unrecognized param_index is ignored (not an error - a forward-
 * compatible no-op, same spirit as mobility_can.py's own "unknown
 * msgtype -> skip" handling).
 *
 * NEW (2026-12-05): indices 5/6/7 - per-sensor trust-to-zero (any
 * nonzero value = trusted/true, 0.0 = untrusted/false). See
 * ekf_update_mag()/ekf_update_gyro()'s own comments for why this is a
 * clean SKIP, not setting the corresponding R to 0 (R=0 means the
 * OPPOSITE - infinite trust). Index 7 (quad) reuses the EXISTING
 * ekf_quad_fusion_enabled flag directly - quad fusion being "on" and
 * quad being "trusted" are the same thing, no need for a second flag.
 *
 * NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * index 8 = gyro_axis_select (0=X,1=Y,2=Z), 9 = ekf_gyro_accel_alpha
 * (the gyro/accel complementary-filter blend weight - see
 * fuse_gyro_accel_rate() below). */
void ekf_tune(uint8_t param_index, float new_value){
	switch (param_index){
	case 0: ekf_q_theta = new_value; break;
	case 1: ekf_q_omega = new_value; break;
	case 2: ekf_r_mag = new_value; break;
	case 3: ekf_r_gyro = new_value; break;
	case 4: ekf_r_quad = new_value; break;
	case 5: ekf_mag_trust = (new_value != 0.0f); break;
	case 6: ekf_gyro_trust = (new_value != 0.0f); break;
	case 7: ekf_quad_fusion_enabled = (new_value != 0.0f); break;
	case 8: gyro_axis_select = (uint8_t)new_value; break;
	case 9: ekf_gyro_accel_alpha = new_value; break;
	default: break;
	}
	// NEW (2026-12-10, later): indices 0-4 are the actual Q/R values - persist them (debounced,
	// see cal_poll()) so a tuned value survives a reset, same as the zero reference already
	// does. Only once a zero reference is known THIS boot - see cal_save_flash_record()'s own
	// comment for why a record can't be written before then.
	if (param_index <= 4 && cal_have_zero){
		tune_flash_dirty = true;
		tune_flash_dirty_tick = HAL_GetTick();
	}
}

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * "fuse gyroscope and accelerometer readings from the imu to get the
 * angular velocity reading" - a complementary filter in the RATE
 * domain. gyro_raw_counts_per_s is the SELECTED axis's direct gyro
 * reading (responsive, but drifts/has bias when integrated).
 * accel_rate is derived by numerically DIFFERENTIATING an
 * accelerometer-based tilt angle (atan2 of the two axes perpendicular
 * to the selected gyro axis) between consecutive calls - noisy
 * sample-to-sample, but has no long-term DC bias the way a raw gyro
 * integral does. Blended: omega = alpha*gyro + (1-alpha)*accel_rate.
 *
 * PHYSICAL CAVEAT, read before trusting alpha<1 to actually help: an
 * accelerometer measures gravity's direction relative to the sensor -
 * it can only see a tilt change for an axis that is NOT aligned with
 * gravity. If the selected gyro axis IS the true vertical (e.g. a
 * steering kingpin standing straight up, measuring pure yaw), the
 * accelerometer axes perpendicular to it never see gravity move at
 * all as that axis rotates - accel_rate would be close to pure noise
 * in that mounting, and ekf_gyro_accel_alpha should stay near 1.0
 * (effectively gyro-only). Verify empirically (STEPS.md) rather than
 * assuming alpha<1 helps.
 *
 * Called once per I2C round (same cadence as ekf_update_gyro()), from
 * the main loop only (i2c_poll(), at I2C_BNO_ACCEL completion) - same
 * as every other EKF function in this file. */
float fuse_gyro_accel_rate(float gyro_raw_counts_per_s, float dt_s){
	int16_t ax = (int16_t)(accel[0] | (accel[1] << 8));
	int16_t ay = (int16_t)(accel[2] | (accel[3] << 8));
	int16_t az = (int16_t)(accel[4] | (accel[5] << 8));

	float a0, a1;  // the two axes PERPENDICULAR to gyro_axis_select, cyclically
	switch (gyro_axis_select){
	case 0:  a0 = (float)ay; a1 = (float)az; break;  // gyro=X -> accel Y,Z
	case 1:  a0 = (float)az; a1 = (float)ax; break;  // gyro=Y -> accel Z,X
	default: a0 = (float)ax; a1 = (float)ay; break;  // gyro=Z -> accel X,Y
	}
	accel_axis_a_raw = a0;  // cached for IMU_DIAG telemetry
	accel_axis_b_raw = a1;

	float tilt_rad = atan2f(a1, a0);
	float tilt_counts = tilt_rad * (EKF_COUNTS_PER_REV / 6.283185307f);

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

/* NEW (autocal_kf_test_F411_now): the shared "set offset + reset EKF
 * state together" primitive - factored out of what used to be all of
 * ekf_zero_calibrate()'s body, now ALSO used by cal_poll()'s
 * CAL_COMPUTING/CAL_IDLE(flash) paths below. theta_now is the actual
 * physical angle (relative to the NEW zero) the wheel is sitting at
 * the moment this is called - 0.0f for the CAN-triggered ZERO_CAL path
 * (the operator is assumed to be physically AT the zero reference when
 * triggering it, same as always), but NOT 0.0f for an autonomous
 * sweep (which ends at the RIGHT SWITCH, ~+135 degrees from zero, not
 * at zero itself) or a flash-loaded warm start (wherever the wheel
 * happens to physically be right now). Passing the wrong theta_now
 * here would silently teleport the filter's belief to the wrong spot -
 * every caller must pass the ACTUAL current position, never a
 * convenient default. */
static void ekf_apply_zero(uint32_t mag_zero, int32_t quad_zero, float theta_now){
	ekf_mag_zero_offset = mag_zero;
	// NEW (2026-12-04): quad is a RELATIVE encoder - needs an absolute
	// reference captured/derived at the SAME physical instant as mag's
	// own zero, so both stay aligned for the quad fusion update (see
	// EKF_QUAD_COUNTS_PER_REV's comment).
	ekf_quad_zero_offset = quad_zero;
	ekf_theta = ekf_wrap(theta_now);
	ekf_omega = 0.0f;
	ekf_P11 = EKF_P_INIT;
	ekf_P12 = 0.0f;
	ekf_P22 = EKF_P_INIT;
}

/* Zero-reference calibration: capture the CURRENT raw AS5600 reading
 * (bias-corrected, if a harmonics fit is already valid - see below) as
 * the new zero offset (so the next mag update reads ~0 at this physical
 * position) and reset the filter state to match immediately, rather
 * than drifting there over several predict/update cycles - same
 * "set offset + reset EKF state together" design as mobility_node.py's
 * _apply_zero(), just running on-chip now instead of on the rpi5.
 * Triggered by a ZERO_CAL CAN frame from the rpi5 - see CAN_ProcessRx().
 *
 * CHANGED (autocal_kf_test_F411_now, 2026-12-09): this is now the
 * ONE-TIME, human-eyeballed step of the whole calibration flow - the
 * operator joysticks the wheel to the physical "front"/zero position,
 * then sends this (no payload - see ZERO_CAL's own comment in the
 * header; the 1-byte orientation this carried 2026-12-09 through
 * 2026-12-10 is REMOVED, the limit switches are now a fixed, symmetric
 * +-135 degrees from zero for every wheel, nothing left to record).
 * Persisted to flash immediately - enough for the wheel's zero to
 * survive a power cycle with no rpi up, per the user's explicit
 * requirement; a LATER boot then reports theta correctly relative to
 * this stored zero immediately (see cal_poll()'s CAL_IDLE warm start
 * below - no automatic motion, the operator jogs it back by hand if
 * needed). If a harmonics fit is ALREADY valid from a previous sweep/boot, it's
 * carried forward into this new flash write unchanged (zero and
 * harmonics are independent facts, each can be (re)established in any
 * order).
 *
 * Correctness note: the raw reading is bias-corrected (cal_current_bias())
 * BEFORE being stored as mag_zero_offset - matching how ekf_update_mag()
 * treats every SUBSEQUENT raw reading. Storing the uncorrected raw value
 * here would make the wheel read as slightly off-zero the very next time
 * it returns to this exact physical position, by cal_current_bias(raw) -
 * a real (if usually small) inconsistency the old autonomous design's
 * CAL_COMPUTING path already avoided for its own midpoint zero (see
 * its history in track.md) but this manual path had not, until now. */
void ekf_zero_calibrate(void){
	uint16_t raw = ((angle[0] & 0x0F) << 8) | angle[1];  // same decode as uart_dbg_poll's `ang`
	float corrected = ekf_wrap((float)raw - cal_current_bias((float)raw));
	uint32_t mag_zero = (uint32_t)(corrected + 0.5f) % (uint32_t)EKF_COUNTS_PER_REV;

	ekf_apply_zero(mag_zero, (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(&htim3), 0.0f);
	cal_have_zero = true;
	cal_save_flash_record();

	cal_state = CAL_ZEROED_FRESH;
	CAN_Send_CalibStatus();
}

/* dir_blocked() itself is defined much further down (the motor-control
 * section) - this forward declaration is for motor_set()'s own
 * limit-switch safety clamp (completely unrelated to calibration,
 * unchanged by any of this), which is called before dir_blocked()'s
 * real definition is reached by the compiler. */
static uint8_t dir_blocked(uint8_t dir);

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09): boot-time calibration
 * is no longer autonomous/limit-switch-driven - see CalState/
 * CalFailReason's own comments in the header for the states, and
 * CAL_BOOT_DELAY_MS/CAL_SAMPLE_PERIOD_MS/etc.'s comments there for the
 * constants. Two SEPARATE, human-driven operations, each triggered by
 * its own CAN command, neither touching the motor itself:
 *
 * 1. ZERO REFERENCE (ekf_zero_calibrate(), above) - the operator
 *    joysticks the wheel to the physical "front" position by eye, then
 *    sends ZERO_CAL. Captures the current raw AS5600 reading as the new
 *    zero and persists it to flash immediately.
 *
 * 2. HARMONICS BIAS FIT (cal_harmonics_sweep_start()/_stop(), below) -
 *    the operator sends HARMONICS_SWEEP_CTRL=START, then manually jogs
 *    the wheel via joystick through the full mechanical range (one
 *    continuous pass, ideally switch to switch), then sends
 *    HARMONICS_SWEEP_CTRL=STOP. While sweeping, every sample pairs the
 *    raw AS5600 reading with a quadrature-encoder-derived "ground
 *    truth" angle (the quad counter has no magnetic harmonic/
 *    eccentricity error over one monotonic pass, unlike the off-board
 *    calibration/harmonics_bias.py pipeline's human-read protractor).
 *    The quad-derived angle's own absolute reference is arbitrary here
 *    (the TIM3 reading at the moment START was received,
 *    cal_sweep_quad_origin below) - any constant offset this
 *    introduces is absorbed by the fit's own a0 term, since only the
 *    harmonic SHAPE matters for the correction. The same 5-coefficient
 *    truncated-Fourier model (a0,a1,b1,a2,b2, order=2) is fit via
 *    accumulated least-squares normal-equations sums
 *    (cal_accumulate_sample()) and a hardcoded 5x5 solve
 *    (cal_solve_5x5()) at STOP - no stored sample array, no external
 *    math library. Requires a zero reference to already be known this
 *    boot (cal_have_zero) - ignored otherwise (CAL_FAIL_NOT_ZEROED).
 *
 * Both results are persisted to flash (calib_flash.h) independently, so
 * every SUBSEQUENT boot can skip straight to a warm start instead of
 * needing either operation repeated - read the AS5600's own live
 * absolute reading right now and derive theta from it directly (see the
 * CAL_IDLE case below) - this is what makes the wheel's position
 * survive a power cycle with no extra flash-wear-prone "snapshot
 * current position" mechanism at all - see track.md.
 *
 * Neither operation ever drives the motor - the limit switches remain
 * purely a drive-time safety interlock (dir_blocked()/motor_set(),
 * unrelated and untouched), never read by calibration code. A failed
 * harmonics fit (implausibly small swept range, or a degenerate solve)
 * leaves any EXISTING zero/harmonics state completely untouched -
 * never a silent wrong result - see CalFailReason. */
static void cal_quad_zero_for_theta(float theta_counts, uint16_t current_tim3_raw, int32_t *out_quad_zero){
	float ticks_from_zero = theta_counts * (EKF_QUAD_COUNTS_PER_REV / EKF_COUNTS_PER_REV);
	int32_t ticks_rounded = (int32_t)(ticks_from_zero + (ticks_from_zero >= 0.0f ? 0.5f : -0.5f));
	*out_quad_zero = (int32_t)current_tim3_raw - ticks_rounded;
}

static uint32_t cal_last_sample_tick = 0;
// running least-squares normal-equations sums for the on-chip harmonic fit - double precision: a
// multi-second sweep at CAL_SAMPLE_PERIOD_MS=10ms accumulates ~1000+ terms, and normal equations
// already square the condition number of the underlying least-squares problem, so float accumulation
// here risks real precision loss that double does not.
static double cal_M[CAL_NUM_COEFFS][CAL_NUM_COEFFS];
static double cal_v[CAL_NUM_COEFFS];
static double cal_sum_y2 = 0.0;
static uint32_t cal_sample_count = 0;
// running UNWRAPPED angular distance traveled since HARMONICS_SWEEP_CTRL=START (monotonic IF the
// operator's manual sweep is one continuous pass, as instructed - see track.md) - its final magnitude
// IS this sweep's domain coverage, no separate circular-gap algorithm needed (unlike
// harmonics_bias.py's own domain_coverage_deg(), which has to handle an unordered SCATTER of
// calibration points instead of one continuous in-order pass).
static float cal_theta_unwrap_total = 0.0f;
static float cal_theta_unwrap_prev_raw = 0.0f;
static bool  cal_theta_unwrap_have_prev = false;
// TIM3 reading at the moment HARMONICS_SWEEP_CTRL=START was received - the fit's own internal
// reference angle (see cal_poll()'s own comment above for why its absolute value doesn't matter,
// only the harmonic SHAPE recovered from it).
static uint16_t cal_sweep_quad_origin = 0;
static float cal_new_coeffs[CAL_NUM_COEFFS] = {0};

/* Accumulates one (raw_mag, ground_truth_angle) sample into the running
 * least-squares normal equations, WITHOUT storing the sample itself -
 * design-matrix row phi = [1, cos(theta), sin(theta), cos(2*theta),
 * sin(2*theta)], theta indexed by the RAW mag reading (matches
 * cal_eval_bias_with_coeffs()'s own convention), y = the bias sample
 * (raw_mag - ground_truth, wrapped) this row is meant to explain. */
static void cal_accumulate_sample(float raw_mag_counts, float y){
	float theta_rad = raw_mag_counts * (6.283185307f / EKF_COUNTS_PER_REV);
	float phi[CAL_NUM_COEFFS] = {
		1.0f, cosf(theta_rad), sinf(theta_rad), cosf(2.0f * theta_rad), sinf(2.0f * theta_rad)
	};
	for (int i = 0; i < CAL_NUM_COEFFS; i++){
		cal_v[i] += (double)phi[i] * (double)y;
		for (int j = i; j < CAL_NUM_COEFFS; j++)
			cal_M[i][j] += (double)phi[i] * (double)phi[j];  // upper triangle only - mirrored in cal_solve_5x5()
	}
	cal_sum_y2 += (double)y * (double)y;
	cal_sample_count++;
}

/* Hardcoded 5x5 Gaussian elimination with partial pivoting - not a
 * generic NxN library call, since CAL_HARMONIC_ORDER (and so
 * CAL_NUM_COEFFS) is fixed at compile time. Returns false (singular) if
 * any pivot magnitude falls below a small epsilon - a degenerate sweep
 * (far too few/duplicate samples) rather than trusting a numerically
 * meaningless "solution". */
static bool cal_solve_5x5(double M[CAL_NUM_COEFFS][CAL_NUM_COEFFS], double v[CAL_NUM_COEFFS],
                           float out_coeffs[CAL_NUM_COEFFS]){
	const int N = CAL_NUM_COEFFS;
	for (int i = 0; i < N; i++)
		for (int j = 0; j < i; j++)
			M[i][j] = M[j][i];  // mirror the upper triangle (accumulated in cal_accumulate_sample) down

	for (int col = 0; col < N; col++){
		int pivot_row = col;
		double pivot_val = fabs(M[col][col]);
		for (int row = col + 1; row < N; row++){
			if (fabs(M[row][col]) > pivot_val){
				pivot_val = fabs(M[row][col]);
				pivot_row = row;
			}
		}
		if (pivot_val < 1e-9) return false;
		if (pivot_row != col){
			for (int k = 0; k < N; k++){
				double tmp = M[col][k]; M[col][k] = M[pivot_row][k]; M[pivot_row][k] = tmp;
			}
			double tmp = v[col]; v[col] = v[pivot_row]; v[pivot_row] = tmp;
		}
		for (int row = col + 1; row < N; row++){
			double factor = M[row][col] / M[col][col];
			for (int k = col; k < N; k++) M[row][k] -= factor * M[col][k];
			v[row] -= factor * v[col];
		}
	}
	double x[CAL_NUM_COEFFS];
	for (int row = N - 1; row >= 0; row--){
		double sum = v[row];
		for (int k = row + 1; k < N; k++) sum -= M[row][k] * x[k];
		x[row] = sum / M[row][row];
	}
	for (int i = 0; i < N; i++) out_coeffs[i] = (float)x[i];
	return true;
}

void cal_poll(void){
	static bool first_call = true;
	static uint32_t boot_tick = 0;
	if (first_call){
		first_call = false;
		boot_tick = HAL_GetTick();  // first cal_poll() call happens essentially at boot (main.c's first
		                            // loop iteration) - close enough to use as the "5 seconds after boot"
		                            // reference without needing a separate boot-time global
	}
	uint32_t now = HAL_GetTick();

	// NEW (2026-12-10, later): flush a debounced TUNE_EKF change to flash once things have been
	// quiet for CAL_TUNE_FLASH_DEBOUNCE_MS - runs every call, independent of cal_state, same as
	// the CAN bus-off/CMD_TTL_MS watchdog checks elsewhere in the main loop. See ekf_tune()/
	// cal_save_flash_record()/TUNE_EKF's own comment in the header for why this is debounced
	// rather than an immediate per-frame write.
	if (tune_flash_dirty && (now - tune_flash_dirty_tick >= CAL_TUNE_FLASH_DEBOUNCE_MS)){
		tune_flash_dirty = false;
		cal_save_flash_record();
	}

	if (cal_state == CAL_IDLE){
		if (now - boot_tick < CAL_BOOT_DELAY_MS) return;   // literal "5 seconds after boot"
		if (!as_ok) return;  // wait for at least one valid AS5600 reading before trusting angle[]/status_as

		CalibFlashRecord rec;
		if (calib_flash_load(&rec)){
			// Boot-time warm start: the AS5600 is absolute, so once the zero reference is
			// known there is no need for any motion at all - just read the CURRENT raw angle
			// and set theta directly, then re-anchor quad fresh (TIM3 has reset to 0 this
			// boot, so the PREVIOUS quad_zero_offset in the record is meaningless - see
			// calib_flash.h's own comment on that field). Harmonics (if the record has a
			// valid fit) are warm-started the same way, independently of the zero itself.
			memcpy(cal_live_coeffs, rec.coeffs, sizeof(cal_live_coeffs));
			cal_live_coeffs_valid = (rec.harmonics_valid != 0);
			cal_last_rmse = rec.fit_rmse;
			cal_last_coverage = rec.domain_coverage;
			cal_have_zero = true;
			// NEW (2026-12-10, later): restore the last-tuned EKF Q/R values too - ekf_init()
			// already seeded these with the compile-time *_DEFAULT, this overrides them with
			// whatever was last tuned-and-saved (identical to the defaults if TUNE_EKF was
			// never called before this record was written).
			ekf_q_theta = rec.ekf_q_theta;
			ekf_q_omega = rec.ekf_q_omega;
			ekf_r_mag = rec.ekf_r_mag;
			ekf_r_gyro = rec.ekf_r_gyro;
			ekf_r_quad = rec.ekf_r_quad;

			uint16_t raw_now = ((angle[0] & 0x0F) << 8) | angle[1];
			float corrected_now = ekf_wrap((float)raw_now - cal_current_bias((float)raw_now));
			float theta_now = ekf_wrap_diff(corrected_now, (float)rec.mag_zero_offset);
			uint16_t tim3_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
			int32_t quad_zero_now;
			cal_quad_zero_for_theta(theta_now, tim3_now, &quad_zero_now);

			ekf_apply_zero(rec.mag_zero_offset, quad_zero_now, theta_now);
			// Theta is now reporting correctly, immediately, relative to the stored zero - no
			// automatic motion (CAL_HOMING was removed - see mobility_peripherals.h's own
			// comment and track.md). If the wheel isn't physically at zero, the operator jogs
			// it back by hand with the joystick, same as any other teleop motion.
			cal_state = CAL_DONE_FROM_FLASH;
		} else {
			// No valid flash record yet - this is the VERY FIRST boot (or flash was somehow
			// cleared). Sit still: theta stays at ekf_init()'s default 0, arbitrary relative
			// to the true zero, no motion, no limit-switch involvement of any kind. Needs one
			// manual ZERO_CAL (the operator joysticks to "front" and sends it) before theta
			// means anything - see ekf_zero_calibrate() above.
			cal_state = CAL_AWAITING_MANUAL_ZERO;
		}
		CAN_Send_CalibStatus();
		return;
	}

	if (cal_state == CAL_HARMONICS_SWEEPING){
		if (now - cal_last_sample_tick < CAL_SAMPLE_PERIOD_MS) return;
		cal_last_sample_tick = now;
		uint16_t raw_mag_now = ((angle[0] & 0x0F) << 8) | angle[1];
		uint16_t tim3_now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
		int32_t ticks_rel = (int32_t)tim3_now - (int32_t)cal_sweep_quad_origin;
		float theta_from_quad = ekf_wrap((float)ticks_rel * (EKF_COUNTS_PER_REV / EKF_QUAD_COUNTS_PER_REV));
		float y = ekf_wrap_diff((float)raw_mag_now, theta_from_quad);
		cal_accumulate_sample((float)raw_mag_now, y);

		if (cal_theta_unwrap_have_prev)
			cal_theta_unwrap_total += ekf_wrap_diff((float)raw_mag_now, cal_theta_unwrap_prev_raw);
		cal_theta_unwrap_have_prev = true;
		cal_theta_unwrap_prev_raw = (float)raw_mag_now;
		return;
	}

	// CAL_AWAITING_MANUAL_ZERO, CAL_ZEROED_FRESH, CAL_DONE_FROM_FLASH, CAL_HARMONICS_DONE,
	// CAL_HARMONICS_FAILED: all idle here - nothing to poll every loop iteration; each only
	// changes in response to a CAN command (ekf_zero_calibrate()/cal_harmonics_sweep_start()/
	// cal_harmonics_sweep_stop(), all called from CAN_ProcessRx()).
}

/* NEW (autocal_kf_test_F411_now, 2026-12-09): HARMONICS_SWEEP_CTRL
 * data0=0 - see cal_poll()'s own comment above for the full design.
 * Resets the accumulator and begins sampling from the wheel's CURRENT
 * position (wherever that is - the operator is about to jog AWAY from
 * here towards one switch, then the other). Ignored (CAL_FAIL_NOT_ZEROED,
 * no state change) if no zero reference is known yet this boot - a
 * harmonics fit on its own is meaningless without one, see
 * cal_harmonics_sweep_stop()'s own comment on why. */
void cal_harmonics_sweep_start(void){
	if (!cal_have_zero){
		cal_fail_reason = CAL_FAIL_NOT_ZEROED;
		CAN_Send_CalibStatus();
		return;
	}
	memset(cal_M, 0, sizeof(cal_M));
	memset(cal_v, 0, sizeof(cal_v));
	cal_sum_y2 = 0.0;
	cal_sample_count = 0;
	cal_theta_unwrap_total = 0.0f;
	cal_theta_unwrap_have_prev = false;
	cal_sweep_quad_origin = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	cal_last_sample_tick = HAL_GetTick();
	cal_fail_reason = CAL_FAIL_NONE;
	cal_state = CAL_HARMONICS_SWEEPING;
	CAN_Send_CalibStatus();
}

/* NEW (autocal_kf_test_F411_now, 2026-12-09): HARMONICS_SWEEP_CTRL
 * data0=1 - see cal_poll()'s own comment above. Solves the fit; on
 * success, applies it to the live EKF and saves it to flash alongside
 * the EXISTING zero reference (already known - see
 * ekf_zero_calibrate(), cal_harmonics_sweep_start()'s own guard
 * requires it). On failure, leaves any existing harmonics fit (and the
 * zero reference) completely untouched - never a silent wrong result.
 *
 * KNOWN CAVEAT (intentional, not fixed - see track.md): mag_zero_offset
 * was captured by ekf_zero_calibrate() using whatever harmonics
 * correction was valid AT THAT TIME (0 if this is the very first
 * calibration, the OLD coeffs if re-zeroing after a previous fit) - it
 * is NOT retroactively recomputed here using the fit just solved. If
 * zero-cal happened before this (the normal, documented order), the
 * true zero point can shift by up to cal_current_bias() evaluated near
 * it once harmonics becomes valid - typically small. If maximum zero
 * accuracy matters more than the extra step, re-send ZERO_CAL once
 * more at the same physical "front" position after this completes. */
void cal_harmonics_sweep_stop(void){
	if (cal_state != CAL_HARMONICS_SWEEPING) return;  // STOP with no matching START - ignore

	float coverage = fabsf(cal_theta_unwrap_total);
	if (coverage < CAL_MIN_COVERAGE_COUNTS){
		cal_fail_reason = CAL_FAIL_RANGE_TOO_SMALL;
		cal_state = CAL_HARMONICS_FAILED;
		CAN_Send_CalibStatus();
		return;
	}
	if (!cal_solve_5x5(cal_M, cal_v, cal_new_coeffs)){
		cal_fail_reason = CAL_FAIL_SOLVE_SINGULAR;
		cal_state = CAL_HARMONICS_FAILED;
		CAN_Send_CalibStatus();
		return;
	}
	// RMSE from the closed-form least-squares residual identity (RSS = sum(y^2) - c.v) -
	// no second pass over the samples needed.
	double dot_cv = 0.0;
	for (int i = 0; i < CAL_NUM_COEFFS; i++) dot_cv += (double)cal_new_coeffs[i] * cal_v[i];
	double rss = cal_sum_y2 - dot_cv;
	float rmse = (cal_sample_count > 0 && rss > 0.0) ? sqrtf((float)(rss / (double)cal_sample_count)) : 0.0f;

	memcpy(cal_live_coeffs, cal_new_coeffs, sizeof(cal_live_coeffs));
	cal_live_coeffs_valid = true;
	cal_last_rmse = rmse;
	cal_last_coverage = coverage;
	cal_fail_reason = CAL_FAIL_NONE;

	cal_save_flash_record();  // already known - this sweep never touches zero (or EKF tuning) itself

	cal_state = CAL_HARMONICS_DONE;
	CAN_Send_CalibStatus();
}

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09): calibration status
 * telemetry - see CALIB_STATUS's own comment in the header for the
 * payload layout. Sent on every calibration state transition (see
 * cal_poll()/ekf_zero_calibrate()/cal_harmonics_sweep_start()/_stop()
 * above) and periodically thereafter from the main loop's existing
 * CAN_TX_PERIOD_MS cadence (main.c), so the rpi5 can see what happened
 * at boot (or during a manual calibration session) any time after it
 * eventually comes up. */
void CAN_Send_CalibStatus(void){
	float coverage = cal_last_coverage;
	int16_t rmse_fixed = (int16_t)(cal_last_rmse * 10.0f + (cal_last_rmse >= 0.0f ? 0.5f : -0.5f));
	uint8_t coverage_bytes[4];
	memcpy(coverage_bytes, &coverage, sizeof(coverage_bytes));

	tx_calib_status.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_calib_status.frame.id = calib_status_msg;
	tx_calib_status.frame.dlc = 8;
	// data0 = CalState, plain byte (CHANGED 2026-12-10: no more orientation bit - see
	// CALIB_STATUS's own comment in the header).
	tx_calib_status.frame.data0 = (uint8_t)cal_state;
	tx_calib_status.frame.data1 = (uint8_t)cal_fail_reason;
	tx_calib_status.frame.data2 = coverage_bytes[0];
	tx_calib_status.frame.data3 = coverage_bytes[1];
	tx_calib_status.frame.data4 = coverage_bytes[2];
	tx_calib_status.frame.data5 = coverage_bytes[3];  // domain coverage, raw-count units, float32 LE
	tx_calib_status.frame.data6 = rmse_fixed & 0xFF;
	tx_calib_status.frame.data7 = (rmse_fixed >> 8) & 0xFF;  // fit RMSE, raw-count units, fixed-point *10
	if (!CANSPI_Transmit(&tx_calib_status)) tx_drop_count++;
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

// NEW: the fused [theta, omega] estimate - additive, see FUSED_DATA's
// comment in mobility_peripherals.h. Sent at FUSED_TX_PERIOD_MS, fully
// independent of CAN_TX_PERIOD_MS's old 2Hz MOTOR_DATA/SENSOR_DATA
// frames, which this does not touch or replace.
//
// BUG FIX (found 2026-12-10, later - user report: "the fused angle goes
// to zero in plot once I reset the stm"): this used to send
// UNCONDITIONALLY from the very first main-loop iteration, including
// during cal_state==CAL_IDLE - the ~5+ second window (CAL_BOOT_DELAY_MS
// plus waiting for the first valid AS5600 reading) BEFORE cal_poll()
// has even checked flash yet, while ekf_theta is still sitting at
// ekf_init()'s compile-time default (0.0f), completely unrelated to
// either the wheel's real position OR any stored zero. A dashboard
// watching right at/after every reset would see theta SNAP TO 0 for
// that whole window before (if a valid flash record exists) snapping
// to the correct warm-started value - easy to misread as "it re-zeros
// to wherever it's sitting on every boot". Once cal_state leaves
// CAL_IDLE (CAL_AWAITING_MANUAL_ZERO/CAL_DONE_FROM_FLASH/etc.), ekf_theta
// is ALREADY correct (or - in the genuinely-never-
// calibrated AWAITING_MANUAL_ZERO case - honestly, documented-as-
// arbitrary 0, not a misleading transient) - see cal_poll(). Fix:
// simply don't send this frame at all while still CAL_IDLE - nothing
// of substance to report yet anyway.
void CAN_Send_FusedData(void){
	if (cal_state == CAL_IDLE) return;
	int16_t theta_i16 = (int16_t)(ekf_theta + 0.5f);   // [0, 4096) fits comfortably in int16
	int16_t omega_i16 = (int16_t)(ekf_omega >= 0.0f ? ekf_omega + 0.5f : ekf_omega - 0.5f);
	// NEW (2026-12-05, wheel_node_test_kf): raw (pre-fusion) gyro rate,
	// same units/rounding as omega_i16 above - see raw_gyro_counts_per_s's
	// own comment. Extends this frame from 5 to 7 bytes (still fits the
	// 8-byte CAN max, 1 spare).
	float raw_gyro = raw_gyro_counts_per_s;
	int16_t raw_gyro_i16 = (int16_t)(raw_gyro >= 0.0f ? raw_gyro + 0.5f : raw_gyro - 0.5f);

	tx_fused.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_fused.frame.id = fused_data_msg;
	tx_fused.frame.dlc = 7;
	tx_fused.frame.data0 = theta_i16 & 0xFF;
	tx_fused.frame.data1 = (theta_i16 >> 8) & 0xFF;      // fused theta, raw AS5600 12-bit units
	tx_fused.frame.data2 = omega_i16 & 0xFF;
	tx_fused.frame.data3 = (omega_i16 >> 8) & 0xFF;      // fused omega, raw AS5600 units/sec
	tx_fused.frame.data4 = (as_ok ? 0x01 : 0x00) | (bno_ok ? 0x02 : 0x00);  // quality byte
	tx_fused.frame.data5 = raw_gyro_i16 & 0xFF;
	tx_fused.frame.data6 = (raw_gyro_i16 >> 8) & 0xFF;   // NEW - raw gyro, same units as omega_i16
	if (!CANSPI_Transmit(&tx_fused)) tx_drop_count++;
}

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * diagnostic-only telemetry for the gyro/accel complementary filter -
 * see IMU_DIAG's own comment in the header. Sent at the same cadence
 * as CAN_Send_MotorFrame()/CAN_Send_FusedData() (see the main loop's
 * CAN_TX_PERIOD_MS gate) - a separate, additive frame, not touching
 * FUSED_DATA/SENSOR_DATA's own layout at all. */
void CAN_Send_ImuDiag(void){
	int16_t raw_gyro_i16 = (int16_t)(raw_gyro_counts_per_s >= 0.0f
	    ? raw_gyro_counts_per_s + 0.5f : raw_gyro_counts_per_s - 0.5f);
	int16_t accel_a_i16 = (int16_t)accel_axis_a_raw;
	int16_t accel_b_i16 = (int16_t)accel_axis_b_raw;
	int16_t fused_i16 = (int16_t)(fused_imu_rate_counts_per_s >= 0.0f
	    ? fused_imu_rate_counts_per_s + 0.5f : fused_imu_rate_counts_per_s - 0.5f);

	tx_imu_diag.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_imu_diag.frame.id = imu_diag_msg;
	tx_imu_diag.frame.dlc = 8;
	tx_imu_diag.frame.data0 = raw_gyro_i16 & 0xFF;
	tx_imu_diag.frame.data1 = (raw_gyro_i16 >> 8) & 0xFF;   // raw (unfused), SELECTED gyro axis
	tx_imu_diag.frame.data2 = accel_a_i16 & 0xFF;
	tx_imu_diag.frame.data3 = (accel_a_i16 >> 8) & 0xFF;    // one of the 2 accel axes used for tilt
	tx_imu_diag.frame.data4 = accel_b_i16 & 0xFF;
	tx_imu_diag.frame.data5 = (accel_b_i16 >> 8) & 0xFF;    // the other accel axis used for tilt
	tx_imu_diag.frame.data6 = fused_i16 & 0xFF;
	tx_imu_diag.frame.data7 = (fused_i16 >> 8) & 0xFF;      // gyro+accel complementary-filtered rate (what feeds the EKF)
	if (!CANSPI_Transmit(&tx_imu_diag)) tx_drop_count++;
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

// NEW (2026-12-05): BUG FIX - "why is it capped in stm". rx.frame.data1
// is the rpi5-side CAN protocol's PWM MAGNITUDE byte, 0-127 (7-bit -
// _to_pwm_bytes() on the rpi5 clamps to this range, the same convention
// rover_mobility's own mobility_node.py uses for its real motors).
// motor_set()'s `pwm` argument, however, is a raw TIM5 compare-register
// value - and TIM5's ARR (htim5.Init.Period, see MX_TIM5_Init() in
// main.c) is 255, NOT 127. Writing the 0-127 byte directly into the
// compare register (what this code did before) means a "full scale"
// commanded pwm (127) only ever reached 127/255 = 49.8% duty cycle -
// HALF the real available torque/speed, regardless of what pwm value
// was ever commanded from the rpi5 side (raising pid_kp/pwm_scale/
// bang_pwm there, as done in an earlier round, could never fix this -
// it's a fixed scale mismatch between the CAN protocol's 7-bit byte
// and this firmware's own 8-bit timer resolution, not a gain issue).
// Fix: scale the received byte up to TIM5's actual 0-255 range before
// handing it to motor_set() - *2 maps [0,127] -> [0,254], clamped to
// 255 defensively in case a non-conforming sender ever sends >127.
#define PWM_BYTE_TO_TIM5_COMPARE(byte) ((uint16_t)((byte) * 2 > 255 ? 255 : (byte) * 2))

// handle one received CAN frame, if any
void CAN_ProcessRx(void){
	if (CANSPI_Receive(&rx)){
		//getting pwm as 1st dir and 2nd pwm
		if (rx.frame.id == exp_pwm_msg){
			last_cmd_tick = HAL_GetTick();
			motor_set(TIM_CHANNEL_3, rx.frame.data0 ? 1 : 0, PWM_BYTE_TO_TIM5_COMPARE(rx.frame.data1));
		}
		else if (rx.frame.id == dr_pwm_msg){
			last_cmd_tick = HAL_GetTick();
			motor_set(TIM_CHANNEL_4, rx.frame.data0 ? 1 : 0, PWM_BYTE_TO_TIM5_COMPARE(rx.frame.data1));
		}
		else if (rx.frame.id == heartbeat_msg){
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
		else if (rx.frame.id == zero_cal_msg){
			// Bare trigger, no payload (CHANGED 2026-12-10: the 1-byte
			// orientation carried 2026-12-09 through 2026-12-10 is
			// removed) - see ekf_zero_calibrate()'s own comment and
			// ZERO_CAL's comment in the header for the full design.
			ekf_zero_calibrate();
		}
		else if (rx.frame.id == harmonics_sweep_ctrl_msg){
			// NEW (autocal_kf_test_F411_now, 2026-12-09): data0=0 start,
			// 1=stop - see cal_poll()'s own comment and HARMONICS_SWEEP_CTRL's
			// comment in the header for the full design.
			if (rx.frame.data0 == 0) cal_harmonics_sweep_start();
			else cal_harmonics_sweep_stop();
		}
		else if (rx.frame.id == tune_ekf_msg){
			// NEW (2026-12-04): runtime EKF_Q_*/EKF_R_* override, no
			// reflash needed - see TUNE_EKF's comment in the header.
			uint8_t param_index = rx.frame.data0;
			uint8_t value_bytes[4] = {
				rx.frame.data1, rx.frame.data2, rx.frame.data3, rx.frame.data4,
			};
			float new_value;
			memcpy(&new_value, value_bytes, sizeof(new_value));
			ekf_tune(param_index, new_value);
		}
		else if (rx.frame.id == set_wheel_id_msg){
			// NEW (wheel_node_test_kf_F401, ported from
			// wheel_node_test_kf_F411): "a terminal command to change FL
			// to FR, BR etc." - see SET_WHEEL_ID's own comment in the
			// header for why this needs no MCP2515 hardware filter changes.
			current_node_id = rx.frame.data0;
			recompute_arbitration_ids();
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
