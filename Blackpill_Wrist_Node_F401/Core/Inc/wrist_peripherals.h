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
#define QUAD_DATA 0b00010   //2 quad encoders + 2 current sensors
#define PWM 0b10010         //PWM for both motors in one frame

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS 200       // 5 Hz telemetry
#define CMD_TTL_MS 200             // both motors stop if no PWM command arrives within this time
#define BUSOFF_CHECK_PERIOD_MS 200

/* Velocity (disabled for now) -----------------------------------------------*/
//#define CPR (1000*4)
//#define RPM_PERIOD_MS 50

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
void CAN_Send_QuadFrame(void);
void CAN_Heartbeat(void);
void CAN_ProcessRx(void);
void CAN_ConfigFilters(void);

// motors
void motors_stop(void);
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm);

// misc
void delay_us(uint16_t us);
//void quad_rpm_update(void);

#endif /* __WRIST_PERIPHERALS_H */
