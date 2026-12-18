/**
  * @file    wrist_peripherals.h
  * @brief   Wrist node application layer: defines, shared state and helpers
  *          (2 quadrature encoders, 2 current sensors, 2 motors, MCP2515 CAN frames).
  */
#ifndef __WRIST_PERIPHERALS_H
#define __WRIST_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include <stdbool.h>
#include <stdint.h>

/* CAN node and message IDs --------------------------------------------------*/
#define wrist 9

#define HEARTBEAT 0b00000   //heartbeat received
#define HEARTBEATED 0b00001 //heartbeat sent back
#define MOTOR_LEFT_SENSORS 0b01100  //left motor sensor frame, type 12, same layout as the wheel nodes
#define MOTOR_RIGHT_SENSORS 0b01101 //right motor sensor frame, type 13
#define PWM 0b10010         //PWM for both motors in one frame

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

#define PWM_FRAME_DLC 4            // left dir, left pwm, right dir, right pwm

/* Motors: left = motor 1 (ROS wrist_l), right = motor 2 (ROS wrist_r) --------*/
#define LEFT_PWM_CH TIM_CHANNEL_3  // PA2, direction DIR1 (PA4)
#define RIGHT_PWM_CH TIM_CHANNEL_4 // PA3, direction DIR2 (PA5)
#define LEFT_QUAD_TIM htim3
#define RIGHT_QUAD_TIM htim2

// Sent for sensors this board doesn't have, read as NaN (same values as the wheel nodes)
#define MAGNET_INVALID 0xFFFF
#define RATE_INVALID (-32768)

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS 10        // 100 Hz sensor frames, same as the wheel nodes (BOARD_PERIOD_MS)
#define CMD_TTL_MS 200             // both motors stop if no PWM command arrives within this time
#define CAN_RX_MAX_PER_PASS 8      // CAN_ProcessRx drains at most this many frames per main-loop pass
// MCP2515 health: one 7-register SPI read every CAN_HEALTH_PERIOD_MS (catches a chip reset, a
// wrong mode, bus-off, dead SPI or an un-ACKed TXB0 / TXB1) -> CANSPI_Recover(). Same as the wheel nodes.
// After a failed recovery (chip not answering) the next attempt waits CAN_RECOVER_RETRY_MS.
#define CAN_HEALTH_PERIOD_MS 10
#define CAN_RECOVER_RETRY_MS 100
#define CAN_LED_RECOVER_OFF_MS 200 // SPI_debug LED goes dark this long after each recovery (visible blink)

/* CubeMX handles (defined in main.c) ----------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;

/* Shared state (defined in wrist_peripherals.c) -----------------------------*/
extern volatile uint16_t adc_buf[2];
extern volatile bool CAN_checker;
extern volatile uint32_t can_init_attempts;
extern volatile uint32_t last_cmd_tick;

/* Functions -----------------------------------------------------------------*/
// CAN
void CAN_Send_Msgs(void);
void CAN_Heartbeat(void);
void CAN_ProcessRx(void);
void CAN_FlushRx(void);
void CAN_ConfigFilters(void);

// motors
void motors_stop(void);
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm);

// misc
void delay_us(uint16_t us);

#endif /* __WRIST_PERIPHERALS_H */
