/**
  * @file    mobility_peripherals.c
  * @brief   Wheel node application layer: I2C sensor sequencer (AS5600 + BNO055), CAN frames,
  *          motor control with limit switches, UART debug output.
  */
#include "mobility_peripherals.h"
#include <stdio.h>
#include "MCP2515.h" // CAN_FaultInjectPoll (test option)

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
// Per-sensor / per-cause I2C failure diagnostics (Live Expressions). Captured in i2c_step_failed()
// BEFORE i2c_bus_recover(), whose HAL_I2C_Init() clears hi2c1.ErrorCode.
volatile uint32_t i2c_fail_as = 0, i2c_fail_bno = 0;   // failed read steps per device
volatile uint32_t i2c_nack_as = 0, i2c_nack_bno = 0;   // of those: plain NACK only (HAL_I2C_ERROR_AF)
volatile uint32_t i2c_timeout_count = 0; // step not finished after I2C_STEP_TIMEOUT_MS (data phase hung;
                                         // also how BERR/ARLO in the DMA phase show up: the I2C1 ER IRQ is off)
volatile uint32_t i2c_start_fail = 0;    // HAL_I2C_Mem_Read_DMA returned HAL_ERROR (address/register phase)
volatile uint32_t i2c_start_busy = 0;    // HAL_I2C_Mem_Read_DMA returned HAL_BUSY (bus BUSY flag stuck)
volatile uint32_t i2c_last_err_code = 0; // hi2c1.ErrorCode of the latest failure (bits: 1 BERR, 2 ARLO, 4 AF, 8 OVR, 0x10 DMA, 0x20 TIMEOUT)
volatile uint8_t  i2c_last_fail_state = 0; // i2c_state of the latest failure (1 AS_STATUS, 2 AS_ANGLE, 3 BNO_STATUS, 4 BNO_ANGVEL)
volatile uint8_t  i2c_last_fail_dev = 0;   // 7-bit address of the latest failure: 0x36 AS5600, 0x28 BNO055
volatile uint32_t i2c_recover_count = 0; // i2c_bus_recover() calls (9 clocks + STOP + re-init)
volatile uint32_t bno_reinit_tries = 0, bno_reinit_ok = 0; // background BNO055 re-inits while it is down

// UART debug: one text line is formatted every UART_DBG_PERIOD_MS and pushed out a byte at a time
// from the main loop (no USART1 IRQ/DMA configured), so it never blocks motor/CAN handling
static char uart_dbg_buf[192]; // longest line ~150 characters
static uint16_t uart_dbg_len = 0, uart_dbg_pos = 0;
static uint32_t last_uart_dbg_tick = 0;

volatile uint16_t adc_buf[2]; // written by ADC DMA (circular)

// drive wheel velocity (CAN_Send_Sensors): DRIVE_QUAD_TIM count and tick at the previous send
static uint16_t drive_prev_count = 0;
static uint32_t drive_prev_tick = 0;
static bool drive_prev_valid = false;
volatile int16_t drive_omega_mrad_s = 0;

// steering angle: AS5600 + BNO055 gyro + quad (STEER_QUAD_TIM), fused (steer_filter.h); started by the first
// successful AS5600 read (magnet bit not checked for now), fed from i2c_poll and steer_poll
SteerFilter steer_filter;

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

// per-switch tick of the last accepted EXTI edge (uint32_t to match HAL_GetTick)
static volatile uint32_t last_edge_left = 0, last_edge_right = 0;

// Limit switches: PB2 = left (blocks dir 0), PB10 = right (blocks dir 1), HIGH = pressed (switch to 3V3, pull-down).
// They are the steering end stops: they block the steering motor (TIM5 CH3) only, never the drive.
// Press: the EXTI callback zeroes the steering PWM if it is moving into the switch, immediately.
// A steering command toward a pressed switch is read but applied as 0; away from it runs normally.
// Release is not tracked: the pin is read at each command, so a released switch unblocks itself.
static uint8_t reported_left = 0, reported_right = 0;   // last state sent in the LIMIT frame
// commanded steering direction (TIM5 CH3 / PA5)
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
	i2c_recover_count++;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) i2c_err_count++; // no Error_Handler at run time; retried on the next fault
	else i2c_apply_filters(); // HAL_I2C_Init's software reset clears the filter register too
}

// I2C1 noise filters: analog filter on (default, made explicit) + digital filter of
// I2C_DIGITAL_FILTER x tPCLK1 (8 x 27.8 ns = ~220 ns at 36 MHz): spikes shorter than that on
// SCL/SDA are ignored instead of being taken as clock edges or START/STOP (BERR / ARLO).
// Every edge is seen ~220 ns later, negligible against the 10 us half-period at 50 kHz.
void i2c_apply_filters(void){
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) i2c_err_count++;
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, I2C_DIGITAL_FILTER) != HAL_OK) i2c_err_count++;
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
	// diagnostics first: i2c_bus_recover() below wipes hi2c1.ErrorCode
	bool is_as = (i2c_state == I2C_AS_STATUS || i2c_state == I2C_AS_ANGLE);
	bool nack_only = !stuck && hi2c1.ErrorCode == HAL_I2C_ERROR_AF;
	i2c_last_err_code = hi2c1.ErrorCode;
	i2c_last_fail_state = (uint8_t)i2c_state;
	i2c_last_fail_dev = is_as ? 0x36 : 0x28;
	if (is_as){ i2c_fail_as++; if (nack_only) i2c_nack_as++; }
	else { i2c_fail_bno++; if (nack_only) i2c_nack_bno++; }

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
			bno_reinit_tries++;
			bno_ok = bno_init(0); // single attempt, ~50 ms worst case
			if (bno_ok) bno_reinit_ok++;
		}
		if (now - i2c_seq_tick < I2C_SEQ_PERIOD_MS) return;
		i2c_seq_tick = now;
		i2c_state = I2C_AS_STATUS;
	}

	if (!i2c_in_flight){
		// after a NACK the HAL aborts the RX DMA; wait for that abort to finish before the next start
		if (hi2c1.hdmarx->State != HAL_DMA_STATE_READY){
			if (now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS){
				i2c_timeout_count++; // the RX DMA abort after a NACK never finished
				i2c_state = i2c_step_failed(true);
			}
			return;
		}
		HAL_StatusTypeDef st = i2c_start_step(i2c_state);
		if (st == HAL_OK) i2c_in_flight = true;
		else {
			if (st == HAL_BUSY) i2c_start_busy++;
			else i2c_start_fail++;
			i2c_state = i2c_step_failed(st == HAL_BUSY);
		}
		return;
	}

	if (i2c_step_err || (!i2c_step_done && now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS)){
		if (!i2c_step_err) i2c_timeout_count++;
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
			// every successful read is used, whatever STATUS bit5 (MD, magnet detected) says: the MD
			// check is off for now (to be improved later)
			steer_filter_mag(&steer_filter, ((uint16_t)(angle[0] & 0x0F) << 8) | angle[1], now);
			i2c_state = bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
			break;
		case I2C_BNO_STATUS:
			i2c_state = I2C_BNO_ANGVEL;
			break;
		case I2C_BNO_ANGVEL:
			status_bn = status_bn_buf;
			angvel[0] = angvel_buf[0];
			angvel[1] = angvel_buf[1];
			// gyro X (the axis the KF test rig used) -> counts/s; only while the BNO055 runs its
			// fusion (SYS_STATUS 5), the same gate as the test rig
			if (status_bn == 5){
				int16_t gx = (int16_t)(angvel[0] | (angvel[1] << 8));
				steer_filter_gyro(&steer_filter,
				        (float)gx * BNO_GYRO_DPS_PER_LSB * (STEER_MAG_COUNTS_PER_REV / 360.0f));
			}
			i2c_state = I2C_IDLE;
			break;
		default:
			i2c_state = I2C_IDLE;
			break;
	}
}

// IMU, AS5600 and steering filter values as text on USART1. Example:
// IMU ok=1 sys=5 gx_raw=-12 gx_mdps=-750 | AS ok=1 st=0x20 ang=1234 | KF ok=1 th=1236 slip=0 | i2c_err=0
// (th: filtered angle in AS5600 counts, before STEER_ZERO; ok=0 also when it is a filter fault)
void uart_dbg_poll(void){
	if (uart_dbg_pos < uart_dbg_len){
		if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE)) huart1.Instance->DR = uart_dbg_buf[uart_dbg_pos++];
		return;
	}
	if (HAL_GetTick() - last_uart_dbg_tick < UART_DBG_PERIOD_MS) return;
	last_uart_dbg_tick = HAL_GetTick();

	int16_t gx = (int16_t)(angvel[0] | (angvel[1] << 8)); // GYR_DATA_X, 16 LSB = 1 dps
	uint16_t ang = ((angle[0] & 0x0F) << 8) | angle[1];   // AS5600 ANGLE, 12 bit
	bool kf_ok = !steer_filter_fault(&steer_filter, last_uart_dbg_tick);
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf),
			"IMU ok=%u sys=%u gx_raw=%d gx_mdps=%ld | AS ok=%u st=0x%02X ang=%u"
			" | KF ok=%u th=%u slip=%lu | i2c_err=%lu nack=%lu to=%lu | canrec=%lu why=%u\r\n",
			bno_ok ? 1u : 0u, (unsigned)status_bn, gx, (long)gx * 125 / 2,
			as_ok ? 1u : 0u, (unsigned)status_as, (unsigned)ang,
			kf_ok ? 1u : 0u, (unsigned)(steer_filter.theta + 0.5f), (unsigned long)steer_filter.slips,
			(unsigned long)i2c_err_count, (unsigned long)(i2c_nack_as + i2c_nack_bno),
			(unsigned long)i2c_timeout_count,
			(unsigned long)canspi_recover_count, (unsigned)canspi_health_last_reason);
	if (n < 0) return;
	uart_dbg_len = (n < (int)sizeof(uart_dbg_buf)) ? n : sizeof(uart_dbg_buf) - 1;
	uart_dbg_pos = 0;
}

// Drive wheel angular velocity in milli-rad/s from the DRIVE_QUAD_TIM count change since the previous call.
// (int16_t) of the uint16 difference keeps a counter wrap (0 <-> 65535) a small signed step.
static int16_t drive_omega_update(void){
	uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&DRIVE_QUAD_TIM);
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

// filtered AS5600 angle -> rad, sign INVERT_STEER_SENSOR (+ = left), minus STEER_ZERO (the
// angle read with the wheel straight) -> 0.0001 rad, -pi..pi;
// invalid while the filter has had no successful AS5600 read in the last
// STEER_FILTER_MAG_TIMEOUT_MS (the magnet bit, STATUS bit5 MD, is not checked for now)
static bool steer_angle_rad(float *out){
	if (!steer_filter_valid(&steer_filter, HAL_GetTick())) return false;
	float a = steer_filter_angle_rad(&steer_filter);
	if (INVERT_STEER_SENSOR) a = -a;
	*out = wrap_pi(a - (float)STEER_ZERO);
	return true;
}

static int16_t steer_angle_e4_rad(void){
	float a;
	if (!steer_angle_rad(&a)) return SENSOR_INVALID;
	return to_field(a * 10000.0f);
}

// Software steering limit: +-STEER_SOFT_LIMIT_DEG from the calibrated front (STEER_ZERO).
// A steering command (contract sign, + = left) that would take the wheel further past the limit
// is applied as 0; turning back toward the front is always allowed. While the angle is unknown
// (filter not valid) the soft limit can't act; the limit switches still do.
static int8_t steer_cmd_sign = 0;          // sign of the last applied steering command (0 = stopped)
volatile bool steer_soft_cut = false;      // the soft limit is holding the steering at 0
volatile uint32_t steer_soft_stops = 0;    // times the soft limit cut the steering (Live Expressions)

static bool steer_soft_limit_hit(int16_t steer){
	float a;
	if (steer == 0 || !steer_angle_rad(&a)) return false;
	const float lim = STEER_SOFT_LIMIT_DEG * (3.14159265f / 180.0f);
	return (steer > 0 && a >= lim) || (steer < 0 && a <= -lim);
}

// every main-loop pass: stop the steering the moment it reaches the limit while still driving into it
void steer_soft_limit_poll(void){
	if (steer_cmd_sign == 0 || !steer_soft_limit_hit(steer_cmd_sign)) return;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__set_PRIMASK(primask);
	steer_cmd_sign = 0;
	steer_soft_cut = true;
	steer_soft_stops++;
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
	int16_t ang = steer_angle_e4_rad();

	tx_sensors.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensors.frame.id = sensors_msg;
	tx_sensors.frame.dlc = 8;
	tx_sensors.frame.data0 = (uint16_t)i_drive & 0xFF;
	tx_sensors.frame.data1 = ((uint16_t)i_drive >> 8) & 0xFF; // drive current, 0.01 A
	tx_sensors.frame.data2 = (uint16_t)i_steer & 0xFF;
	tx_sensors.frame.data3 = ((uint16_t)i_steer >> 8) & 0xFF; // steer current, 0.01 A
	tx_sensors.frame.data4 = (uint16_t)omega & 0xFF;
	tx_sensors.frame.data5 = ((uint16_t)omega >> 8) & 0xFF;   // drive velocity, 0.001 rad/s
	tx_sensors.frame.data6 = (uint16_t)ang & 0xFF;
	tx_sensors.frame.data7 = ((uint16_t)ang >> 8) & 0xFF;     // steering angle, 0.0001 rad
	if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_sensors)) tx_drop_count++;
}

// I2C_debug LED condition: IMU running and AS5600 answering (as_ok is cleared on a failed read).
// The AS5600 magnet-detected bit (STATUS bit5 MD) is not checked for now (to be improved later).
bool i2c_sensors_ok(void){
	return bno_ok && as_ok;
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

static void heartbeat_led_pulse(uint32_t now); // heartbeat LED, below CAN_Heartbeat

// heartbeat_reply, DLC 8:
//   data0-1 : uint16 LE sum of the request bytes
//   data2   : state (STATE_BIT_*): restarted (boot until RESTARTED_HOLD_MS after the first reply),
//             limit_left, limit_right, filter_fault (steering angle unknown, or quad slipped
//             against the AS5600 in the last second), steer_cut (the +-130 deg software limit is
//             holding the steering), motors_timed_out
//   data3   : PROTOCOL_VERSION   data4-5 : CONFIG_HASH (LE)
//   data6   : last applied MOTORS sequence (0 = none since boot)   data7 : overflows (not counted, 0)
void CAN_Heartbeat(void){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;
	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
	if (limit_left()) state |= 1u << STATE_BIT_LIMIT_LEFT;
	if (limit_right()) state |= 1u << STATE_BIT_LIMIT_RIGHT;
	if (steer_filter_fault(&steer_filter, now)) state |= 1u << STATE_BIT_FILTER_FAULT;
	if (steer_soft_cut) state |= 1u << STATE_BIT_STEER_CUT;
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
	else heartbeat_led_pulse(now);
}

// Heartbeat LED (PC13, the CAN_DEBUG LED): each heartbeat reply queued lights it for
// HEARTBEAT_LED_ON_MS, then it stays dark at least HEARTBEAT_LED_OFF_MS before the next pulse.
// ROS sends a heartbeat every 100 ms, so while they flow the LED blinks steadily; with no
// heartbeats it stays dark. PC13 drives the Blackpill's on-board LED, which lights when the
// pin is LOW: flip HEARTBEAT_LED_ON if your LED lights on HIGH instead.
#define HEARTBEAT_LED_ON GPIO_PIN_RESET
#define HEARTBEAT_LED_OFF (HEARTBEAT_LED_ON == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HEARTBEAT_LED_ON_MS 200u
#define HEARTBEAT_LED_OFF_MS 200u
static bool hb_led_lit = false;
static uint32_t hb_led_tick = 0; // when the LED last changed

static void heartbeat_led_pulse(uint32_t now){
	if (hb_led_lit || now - hb_led_tick < HEARTBEAT_LED_OFF_MS) return;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, HEARTBEAT_LED_ON);
	hb_led_lit = true;
	hb_led_tick = now;
}

void heartbeat_led_poll(void){
	uint32_t now = HAL_GetTick();
	if (!hb_led_lit || now - hb_led_tick < HEARTBEAT_LED_ON_MS) return;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, HEARTBEAT_LED_OFF);
	hb_led_lit = false;
	hb_led_tick = now;
}

// TTL expiry / CAN re-init: zero both PWMs, leave DIR pins and cmd_dir_exp as commanded
void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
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

// steering filter with this board's noise values (board_config.h, from configs/boards/<wheel>.yaml)
void steer_init(void){
	const SteerFilterNoise noise = {
		.q_theta = (float)STEER_FILTER_Q_THETA,
		.q_omega = (float)STEER_FILTER_Q_OMEGA,
		.r_mag = (float)STEER_FILTER_R_MAG,
		.r_gyro = (float)STEER_FILTER_R_GYRO,
		.r_quad = (float)STEER_FILTER_R_QUAD,
	};
	steer_filter_init(&steer_filter, &noise);
}

// one predict + quad update per ms (the filter skips the passes in between)
void steer_poll(void){
	steer_filter_step(&steer_filter, HAL_GetTick(), (uint16_t)__HAL_TIM_GET_COUNTER(&STEER_QUAD_TIM));
}

void uart_dbg_boot(bool can_ok){
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf), "BOOT bno_ok=%u can_ok=%u\r\n",
			bno_ok ? 1u : 0u, can_ok ? 1u : 0u);
	if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)uart_dbg_buf, n, 50); // blocking is fine at boot
}

// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. Motor commands first (they get RXB0). Call before CANSPI_Initialize().
void CAN_ConfigFilters(void){
	// RXF0/1 (RXB0) = MOTORS + HEARTBEAT, RXF2 (RXB1) = sensor check (unused slots repeat the last id)
	const uint16_t ids[] = { motors_msg, heartbeat_msg, sensor_check_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// discard whatever the MCP2515 already holds (frames received during the boot delays or before a re-init)
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++){
		(void)CANSPI_Receive(&rx);
	}
}

// Test only (CAN_FAULT_INJECT 1): break the MCP2515 every CAN_FAULT_INJECT_PERIOD_MS, alternating
// a RESET instruction (same end state as a brown-out: config mode, registers at default) and
// a CANCTRL write to listen-only (same as a garbled SPI write). The health check must catch
// both within CAN_HEALTH_PERIOD_MS and CANSPI_Recover() must bring the node back.
void CAN_FaultInjectPoll(void){
#if CAN_FAULT_INJECT
	static uint32_t last = 0;
	static bool reset_next = true;
	uint32_t now = HAL_GetTick();
	if (now - last < CAN_FAULT_INJECT_PERIOD_MS) return;
	last = now;
	if (reset_next) MCP2515_Reset();
	else MCP2515_WriteByte(MCP2515_CANCTRL, 0x60); // REQOP 011 = listen-only
	reset_next = !reset_next;
#endif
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
	steer_soft_cut = steer_soft_limit_hit(steer);
	if (steer_soft_cut) steer = 0;   // past the software limit and turning further: hold
	steer_cmd_sign = (int8_t)((steer > 0) - (steer < 0));
	motor_set(TIM_CHANNEL_4, duty_to_dir(drive, INVERT_DRIVE_MOTOR), duty_to_compare(drive));
	motor_set(TIM_CHANNEL_3, duty_to_dir(steer, INVERT_STEER_MOTOR), duty_to_compare(steer)); // limit switches still block
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeat / sensor check frames are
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
