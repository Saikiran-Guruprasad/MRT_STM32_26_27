#include "mobility_peripherals.h"

/* Sensors */
volatile uint16_t adc_buf[2];         // [0] steering current, [1] drive current
uint8_t angle[2], angvel[2];          // AS5600 angle (high byte first), gyro X (low byte first)
static uint8_t status_as, status_bn;
static uint8_t status_as_buf, status_bn_buf, angle_buf[2], angvel_buf[2];
static bool as_ok = false, bno_ok = false;
static uint32_t as_tick = 0;          // time of the last AS5600 reading

/* I2C */
static I2C_SeqState i2c_state = I2C_IDLE;
static bool i2c_in_flight = false;
static volatile bool i2c_step_done = false, i2c_step_err = false;
static uint32_t i2c_step_tick = 0, i2c_seq_tick = 0, bno_retry_tick = 0;
static uint32_t i2c_err_count = 0;

/* CAN */
volatile bool CAN_checker = false;
static const uint16_t motors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTORS_TYPE);
static const uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_TYPE);
static const uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_REPLY_TYPE);
static const uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSORS_CHECK);
static const uint16_t motor1_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR1_SENSORS_TYPE);
static const uint16_t motor2_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR2_SENSORS_TYPE);
static uCAN_MSG rx;
static uint32_t first_reply_tick = 0;
static bool hb_led_lit = false;
static uint32_t hb_led_tick = 0;

/* Motors and limit switches */
volatile uint32_t last_motors_tick = 0;
volatile bool motors_timed_out = true;
static uint8_t last_seq = 0;
static volatile uint8_t steer_dir = 0;
static volatile uint32_t last_edge[2] = {0, 0};   // [0] left, [1] right

/* ---------------- I2C sensors ---------------- */

// DMA read finished
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
	if (hi2c->Instance == I2C1) i2c_step_done = true;
}

// DMA read failed
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
	if (hi2c->Instance == I2C1) i2c_step_err = true;
}

// set SCL or SDA by hand, then wait ~5 us
static void i2c_pin(uint16_t pin, GPIO_PinState level){
	HAL_GPIO_WritePin(GPIOB, pin, level);
	for (volatile uint32_t d = 0; d < 200; d++);
}

// free a stuck bus: clock SCL, send STOP, restart I2C
static void i2c_bus_recover(void){
	GPIO_InitTypeDef g = {0};
	HAL_I2C_DeInit(&hi2c1);
	HAL_GPIO_WritePin(GPIOB, I2C_SCL_PIN | I2C_SDA_PIN, GPIO_PIN_SET);
	g.Pin = I2C_SCL_PIN | I2C_SDA_PIN;
	g.Mode = GPIO_MODE_OUTPUT_OD;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOB, &g);
	for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, I2C_SDA_PIN) == GPIO_PIN_RESET; i++){
		i2c_pin(I2C_SCL_PIN, GPIO_PIN_RESET);
		i2c_pin(I2C_SCL_PIN, GPIO_PIN_SET);
	}
	i2c_pin(I2C_SCL_PIN, GPIO_PIN_RESET);
	i2c_pin(I2C_SDA_PIN, GPIO_PIN_RESET);
	i2c_pin(I2C_SCL_PIN, GPIO_PIN_SET);
	i2c_pin(I2C_SDA_PIN, GPIO_PIN_SET);

	HAL_I2C_Init(&hi2c1);
	HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
	HAL_I2CEx_ConfigDigitalFilter(&hi2c1, I2C_DIGITAL_FILTER);
}

// start the IMU in NDOF mode
static bool bno_init(void){
	uint8_t v = 0;
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_CHIP_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
		return false;
	} else if (v != BNO_CHIP_ID){
		return false;
	}
	v = 0;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_PAGE_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
		return false;
	}
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
		return false;
	} else if ((v & 0x0F) == BNO_MODE_NDOF){
		return true;   // already running
	} else if ((v & 0x0F) != BNO_MODE_CONFIG){
		// other mode: go to CONFIG first
		v = BNO_MODE_CONFIG;
		if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
			return false;
		}
		HAL_Delay(25);
	}
	v = BNO_MODE_NDOF;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
		return false;
	}
	HAL_Delay(20);
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK){
		return false;
	} else if ((v & 0x0F) == BNO_MODE_NDOF){
		return true;
	} else {
		return false;
	}
}

// start the DMA read for the current step
static HAL_StatusTypeDef i2c_start_step(void){
	i2c_step_done = false;
	i2c_step_err = false;
	i2c_step_tick = HAL_GetTick();
	switch (i2c_state){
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

// a read failed: recover the bus if needed, return the next step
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

// read AS5600 then BNO055, one small step per call
void i2c_poll(void){
	uint32_t now = HAL_GetTick();

	if (i2c_state == I2C_IDLE){
		if (!bno_ok && now - bno_retry_tick >= BNO_RETRY_MS){
			bno_retry_tick = now;
			bno_ok = bno_init();
		}
		if (now - i2c_seq_tick < I2C_SEQ_PERIOD_MS) return;
		i2c_seq_tick = now;
		i2c_state = I2C_AS_STATUS;
	}

	bool timeout = now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS;

	if (!i2c_in_flight){
		if (hi2c1.hdmarx->State != HAL_DMA_STATE_READY){   // DMA still busy
			if (timeout) i2c_state = i2c_step_failed(true);
			return;
		}
		HAL_StatusTypeDef st = i2c_start_step();
		if (st == HAL_OK) i2c_in_flight = true;
		else i2c_state = i2c_step_failed(st == HAL_BUSY);
		return;
	}

	if (i2c_step_err || (!i2c_step_done && timeout)){
		i2c_in_flight = false;
		i2c_state = i2c_step_failed(!i2c_step_err);
		return;
	}
	if (!i2c_step_done) return;
	i2c_in_flight = false;

	// read done: save the values, go to the next step
	switch (i2c_state){
		case I2C_AS_STATUS:
			i2c_state = I2C_AS_ANGLE;
			break;
		case I2C_AS_ANGLE:
			as_ok = true;
			as_tick = now;
			status_as = status_as_buf;
			angle[0] = angle_buf[0];
			angle[1] = angle_buf[1];
			i2c_state = bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
			break;
		case I2C_BNO_STATUS:
			i2c_state = I2C_BNO_ANGVEL;
			break;
		default:
			status_bn = status_bn_buf;
			angvel[0] = angvel_buf[0];
			angvel[1] = angvel_buf[1];
			i2c_state = I2C_IDLE;
			break;
	}
}

// both sensors answering
bool i2c_sensors_ok(void){
	return bno_ok && as_ok;
}

/* ---------------- Motors and limit switches ---------------- */

// is the switch on this side pressed? 0 = left (PB2), 1 = right (PB10)
static uint8_t dir_blocked(uint8_t dir){
	return HAL_GPIO_ReadPin(GPIOB, dir == 0 ? GPIO_PIN_2 : GPIO_PIN_10) == GPIO_PIN_SET;
}

// stop both motors
void motors_stop(void){
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
}

// duty -1000..1000 to PWM 0..255
static uint16_t duty_to_pwm(int16_t v){
	uint32_t a = (v < 0) ? -v : v;
	return (a * 255u + MOTORS_RAW_MAX / 2) / MOTORS_RAW_MAX;
}

// run both motors, seq 0 = stop
static void motors_apply(int16_t drive, int16_t steer, uint8_t seq){
	if (seq == 0) drive = steer = 0;
	else last_seq = seq;
	last_motors_tick = HAL_GetTick();
	motors_timed_out = false;

	uint8_t drive_dir = (drive > 0) ^ INVERT_DRIVE_MOTOR;
	uint8_t dir = (steer > 0) ^ INVERT_STEER_MOTOR;

	HAL_GPIO_WritePin(GPIOA, DRIVE_DIR_PIN, drive_dir);
	__HAL_TIM_SET_COMPARE(&htim5, DRIVE_PWM_CH, duty_to_pwm(drive));

	// interrupts off so a switch press can't slip in between
	__disable_irq();
	steer_dir = dir;
	HAL_GPIO_WritePin(GPIOA, STEER_DIR_PIN, dir);
	__HAL_TIM_SET_COMPARE(&htim5, STEER_PWM_CH, dir_blocked(dir) ? 0 : duty_to_pwm(steer));
	__enable_irq();
}

// limit switch pressed: stop steering if moving into it
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2) dir = 0;
	else if (GPIO_Pin == GPIO_PIN_10) dir = 1;
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return;
	if (now - last_edge[dir] < DEBOUNCE_TIME) return;
	last_edge[dir] = now;
	if (steer_dir == dir) __HAL_TIM_SET_COMPARE(&htim5, STEER_PWM_CH, 0);
}

/* ---------------- CAN ---------------- */

// only receive these IDs
void CAN_ConfigFilters(void){
	const uint16_t ids[] = { motors_msg, heartbeat_msg, sensor_check_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// throw away old frames
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++) CANSPI_Receive(&rx);
}

// send one frame per motor: steering in TXB0, drive in TXB1
void CAN_Send_Msgs(void){
	uint8_t time = HAL_GetTick() & 0x3F;   // board time, 6 bits
	uint16_t steer_enc = __HAL_TIM_GET_COUNTER(&STEER_QUAD_TIM);
	uint16_t drive_enc = __HAL_TIM_GET_COUNTER(&DRIVE_QUAD_TIM);

	// values that are not available stay invalid (NaN in ROS)
	uint16_t magnet = MAGNET_INVALID;
	int16_t rate = RATE_INVALID;
	if (as_ok) magnet = ((angle[0] & 0x0F) << 8) | angle[1];
	if (bno_ok && status_bn == 5){   // 5 = IMU running
		rate = (int16_t)(angvel[0] | (angvel[1] << 8));
		if (rate == RATE_INVALID) rate = -32767;
	}

	// motor 1: steering
	uCAN_MSG tx = {0};
	tx.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx.frame.id = motor1_msg;
	tx.frame.dlc = MOTOR1_SENSORS_LENGTH;
	tx.frame.data0 = time | (dir_blocked(0) << 6) | (dir_blocked(1) << 7);   // time + limit switches
	tx.frame.data1 = adc_buf[0] >> 4;   // raw current, top 8 of the 12 ADC bits
	tx.frame.data2 = steer_enc & 0xFF;
	tx.frame.data3 = steer_enc >> 8;
	tx.frame.data4 = magnet & 0xFF;
	tx.frame.data5 = magnet >> 8;
	tx.frame.data6 = (uint16_t)rate & 0xFF;
	tx.frame.data7 = (uint16_t)rate >> 8;
	CANSPI_TransmitMailbox(CANSPI_TXB0, &tx);

	// motor 2: drive, has no switches, magnet or gyro
	tx.frame.id = motor2_msg;
	tx.frame.dlc = MOTOR2_SENSORS_LENGTH;
	tx.frame.data0 = time;
	tx.frame.data1 = adc_buf[1] >> 4;   // raw current, top 8 of the 12 ADC bits
	tx.frame.data2 = drive_enc & 0xFF;
	tx.frame.data3 = drive_enc >> 8;
	tx.frame.data4 = MAGNET_INVALID & 0xFF;
	tx.frame.data5 = MAGNET_INVALID >> 8;
	tx.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	CANSPI_TransmitMailbox(CANSPI_TXB1, &tx);
}

// reply with the sensor status
static void CAN_Send_SensorCheck(void){
	uCAN_MSG tx = {0};
	tx.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx.frame.id = sensor_check_msg;
	tx.frame.dlc = 4;
	tx.frame.data0 = status_as;
	tx.frame.data1 = status_bn;
	tx.frame.data2 = bno_ok;
	tx.frame.data3 = i2c_err_count & 0xFF;
	CANSPI_Transmit(&tx);
}

// reply to a heartbeat and blink the LED
static void CAN_Heartbeat(uint16_t sum){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;

	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
	if (dir_blocked(0)) state |= 1u << STATE_BIT_LIMIT_LEFT;
	if (dir_blocked(1)) state |= 1u << STATE_BIT_LIMIT_RIGHT;
	if (as_tick == 0 || now - as_tick > MAGNET_LOST_MS) state |= 1u << STATE_BIT_MAGNET_LOST;
	if (motors_timed_out) state |= 1u << STATE_BIT_MOTORS_TIMED_OUT;

	uCAN_MSG tx = {0};
	tx.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx.frame.id = heartbeated_msg;
	tx.frame.dlc = 8;
	tx.frame.data0 = sum & 0xFF;
	tx.frame.data1 = sum >> 8;
	tx.frame.data2 = state;
	tx.frame.data3 = PROTOCOL_VERSION;
	tx.frame.data4 = CONFIG_HASH & 0xFF;
	tx.frame.data5 = CONFIG_HASH >> 8;
	tx.frame.data6 = last_seq;
	if (!CANSPI_Transmit(&tx)) return;

	if (!hb_led_lit && now - hb_led_tick >= HEARTBEAT_LED_MS){
		HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);   // LED on (active low)
		hb_led_lit = true;
		hb_led_tick = now;
	}
}

// turn the heartbeat LED off again
void heartbeat_led_poll(void){
	uint32_t now = HAL_GetTick();
	if (!hb_led_lit || now - hb_led_tick < HEARTBEAT_LED_MS) return;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
	hb_led_lit = false;
	hb_led_tick = now;
}

// handle received frames, only the newest motor command is used
void CAN_ProcessRx(void){
	bool have_motors = false;
	int16_t drive = 0, steer = 0;
	uint8_t seq = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break;
			continue;
		}
		if (rx.frame.id == motors_msg && rx.frame.dlc == MOTORS_LENGTH){
			int16_t d = (int16_t)(rx.frame.data0 | (rx.frame.data1 << 8));
			int16_t s = (int16_t)(rx.frame.data2 | (rx.frame.data3 << 8));
			if (d > MOTORS_RAW_MAX || d < -MOTORS_RAW_MAX) continue;   // out of range
			if (s > MOTORS_RAW_MAX || s < -MOTORS_RAW_MAX) continue;
			have_motors = true;
			drive = d;
			steer = s;
			seq = rx.frame.data4;
		}
		else if (rx.frame.id == heartbeat_msg && rx.frame.dlc >= HEARTBEAT_LENGTH){
			CAN_Heartbeat(rx.frame.data0 + rx.frame.data1);
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
	}
	if (have_motors) motors_apply(drive, steer, seq);
}

/* ---------------- Misc ---------------- */

// wait in microseconds
void delay_us(uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}
