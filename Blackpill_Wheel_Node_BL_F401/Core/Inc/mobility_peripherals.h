/**
  * @file    mobility_peripherals.h
  * @brief   Wheel node application layer: defines, shared state and helpers
  *          (AS5600 + BNO055 over I2C, MCP2515 CAN frames, motors, limit switches, UART debug).
  */
#ifndef __MOBILITY_PERIPHERALS_H
#define __MOBILITY_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include <stdbool.h>
#include <stdint.h>

/* I2C devices ---------------------------------------------------------------*/
#define BNO_AD (0x28 << 1)
#define AS5600_AD (0x36 << 1)

#define ANGLE_REG 0x0E
#define AS_STATUS_REG 0x0B
#define ANG_VEL 0x14
#define BN_STATUS_REG 0x39

#define BNO_CHIP_ID_REG 0x00
#define BNO_CHIP_ID 0xA0
#define BNO_PAGE_ID_REG 0x07
#define BNO_OPR_MODE_REG 0x3D
#define BNO_MODE_CONFIG 0x00
#define BNO_MODE_NDOF 0x0C

#define I2C_SEQ_PERIOD_MS 10    // one AS5600 + BNO055 read sequence every 10 ms
#define I2C_STEP_TIMEOUT_MS 20  // a single DMA read taking longer than this = bus stuck -> recover
#define BNO_RETRY_MS 1000       // re-init the BNO055 this often while it isn't responding

#define UART_DBG_PERIOD_MS 100  // IMU debug line on USART1 (PA9 TX, 115200 8N1) at 10 Hz

/* CAN node and message IDs --------------------------------------------------*/
#define RPI 0
#define FR 1
#define FL 2
#define BR 3
#define BL 4

#define MOTOR_DATA 0b00000
#define SENSOR_DATA 0b00001
#define SENSORS_CHECK 0b00011

#define HEARTBEAT 0b00010 //ritvik sends
#define HEARTBEATED 0b00110 //send back

#define EXPLICIT_PWM 0b00111
#define DRIVE_PWM 0b01000

#define PWM_INTERRUPT 0b01010

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS 500 // 2 Hz telemetry
#define CMD_TTL_MS 200 // both motors stop if no PWM command (for either motor) arrives within this time
#define BUSOFF_CHECK_PERIOD_MS 200

#define DEBOUNCE_TIME 20 //in ms

/* Types ---------------------------------------------------------------------*/
typedef enum {
    I2C_IDLE,
    I2C_AS_STATUS,
    I2C_AS_ANGLE,
    I2C_BNO_STATUS,
    I2C_BNO_ANGVEL
} I2C_SeqState;

/* CubeMX handles (defined in main.c) ----------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;
extern UART_HandleTypeDef huart1;

/* Shared state (defined in mobility_peripherals.c) --------------------------*/
extern volatile uint16_t adc_buf[2];
extern volatile bool bno_ok;
extern volatile bool CAN_checker;
extern volatile uint32_t can_init_attempts;
extern volatile uint32_t last_cmd_tick;

/* Functions -----------------------------------------------------------------*/
// I2C / sensors
void i2c_bus_recover(void);
void imu_boot_init(uint32_t timeout_ms);
void i2c_seq_sync(void);
void i2c_poll(void);

// UART debug
void uart_dbg_boot(bool can_ok);
void uart_dbg_poll(void);

// CAN
void CAN_Send_MotorFrame(void);
void CAN_Send_SensorCheck(void);
void CAN_PWMInterrupt(void);
void CAN_Heartbeat(void);
void CAN_ProcessRx(void);
void CAN_ConfigFilters(void);

// motors / limit switches
void motors_stop(void);
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm);
void limit_poll(void);

// misc
void delay_us(uint16_t us);
float vel(uint16_t curr_count);

#endif /* __MOBILITY_PERIPHERALS_H */
