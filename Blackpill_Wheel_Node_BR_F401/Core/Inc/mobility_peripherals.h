#ifndef __MOBILITY_PERIPHERALS_H
#define __MOBILITY_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include "board_config.h"
#include <stdbool.h>
#include <stdint.h>

/* I2C addresses */
#define BNO_AD (0x28 << 1)      // IMU
#define AS5600_AD (0x36 << 1)   // magnetic encoder

/* AS5600 registers */
#define ANGLE_REG 0x0E
#define AS_STATUS_REG 0x0B

/* BNO055 registers */
#define ANG_VEL 0x14
#define BN_STATUS_REG 0x39
#define BNO_CHIP_ID_REG 0x00
#define BNO_CHIP_ID 0xA0
#define BNO_PAGE_ID_REG 0x07
#define BNO_OPR_MODE_REG 0x3D
#define BNO_MODE_CONFIG 0x00
#define BNO_MODE_NDOF 0x0C

/* I2C settings */
#define I2C_SCL_PIN GPIO_PIN_6
#define I2C_SDA_PIN GPIO_PIN_7
#define I2C_SEQ_PERIOD_MS 10     // read sensors every 10 ms
#define I2C_STEP_TIMEOUT_MS 20   // longer than this = bus stuck
#define BNO_RETRY_MS 1000        // retry the IMU every 1 s
#define I2C_DIGITAL_FILTER 8     // noise filter

/* CAN settings */
#define SENSORS_CHECK 0b00011
#define MAKE_ARBITRATION_ID(node, msg) (((node) << ID_SHIFT) | (msg))
#define CAN_RX_MAX_PER_PASS 8
#define CAN_HEALTH_PERIOD_MS 10      // check the CAN chip every 10 ms
#define CAN_RECOVER_RETRY_MS 100     // retry if it is down
#define CAN_LED_RECOVER_OFF_MS 200   // LED off time after a recovery
#define HEARTBEAT_LED_MS 200

/* Motor pins: left wheels have the PWM channels swapped */
#if (NODE_ID == 2) || (NODE_ID == 4)
#define DRIVE_PWM_CH TIM_CHANNEL_3
#define STEER_PWM_CH TIM_CHANNEL_4
#else
#define DRIVE_PWM_CH TIM_CHANNEL_4
#define STEER_PWM_CH TIM_CHANNEL_3
#endif
#define DRIVE_DIR_PIN GPIO_PIN_4
#define STEER_DIR_PIN GPIO_PIN_5

/* Encoders */
#define DRIVE_QUAD_TIM htim3
#define STEER_QUAD_TIM htim2

#define DEBOUNCE_TIME 20   // limit switch, ms

/* I2C read steps */
typedef enum {
	I2C_IDLE,
	I2C_AS_STATUS,
	I2C_AS_ANGLE,
	I2C_BNO_STATUS,
	I2C_BNO_ANGVEL
} I2C_SeqState;

/* From main.c */
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;

/* Shared variables */
extern volatile uint16_t adc_buf[2];         // [0] steering current, [1] drive current
extern uint8_t angle[2], angvel[2];          // raw AS5600 angle, raw gyro X
extern volatile bool CAN_checker;            // CAN chip working
extern volatile uint32_t last_motors_tick;   // time of the last motor command
extern volatile bool motors_timed_out;       // no motor command for too long

/* Functions */
void i2c_poll(void);
bool i2c_sensors_ok(void);
void motors_stop(void);
void CAN_ConfigFilters(void);
void CAN_FlushRx(void);
void CAN_ProcessRx(void);
void CAN_Send_Msgs(void);
void heartbeat_led_poll(void);
void delay_us(uint16_t us);

#endif
