/**
  * @file    lb_peripherals.h
  * @brief   Link base (LB) node application layer: defines, shared state and helpers
  *          (1 motor with an end-stop switch in each direction, 1 quadrature encoder,
  *          1 current sensor, MCP2515 CAN frames).
  */
#ifndef __LB_PERIPHERALS_H
#define __LB_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include <stdbool.h>
#include <stdint.h>

/* CAN node and message IDs --------------------------------------------------*/
#define lb 5                 // link base node (ROS configs/can/nodes.yaml "base" still says 8; wrist = 9, gripper = 10)

#define HEARTBEAT 0b00000      //heartbeat received
#define HEARTBEATED 0b00001    //heartbeat sent back
#define QUAD_DATA 0b00010      //quad encoder + current sensor
#define PWM_INTERRUPT 0b01010  //limit-switch state (sent on change)
#define PWM 0b10010            //PWM for the motor

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

// PWM frame: data0 = dir, data1 = pwm. Only those 2 bytes are used; a longer frame is accepted and
// the rest ignored (ROS base.yaml "motors" still sends 4 bytes, the 2nd motor's dir + pwm).
#define PWM_FRAME_MIN_DLC 2

/* Motor and limit switches --------------------------------------------------*/
// One motor: TIM5 CH3 (PA2) + DIR1 (PA4). TIM5 CH4 / DIR2 (PA5) and the TIM2 encoder are not used.
#define MOTOR_PWM_CH TIM_CHANNEL_3
// Both switches limit the one motor, each in one direction: PB2 blocks direction 0, PB10 blocks
// direction 1 (rising edge, pull-down, high = pressed). The other direction stays free, so the
// motor can always back off a pressed switch.
#define DEBOUNCE_TIME 20           // ms, PLACEHOLDER: set to the switch's bounce time

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS 20        // 50 Hz telemetry, same as the wheel and wrist nodes
#define CMD_TTL_MS 200             // the motor stops if no PWM command arrives within this time
#define CAN_RX_MAX_PER_PASS 8      // CAN_ProcessRx drains at most this many frames per main-loop pass
// MCP2515 health: one 7-register SPI read every CAN_HEALTH_PERIOD_MS (catches a chip reset, a
// wrong mode, bus-off, dead SPI or an un-ACKed TXB0) -> CANSPI_Recover(). Same as the wheel nodes.
// After a failed recovery (chip not answering) the next attempt waits CAN_RECOVER_RETRY_MS.
#define CAN_HEALTH_PERIOD_MS 10
#define CAN_RECOVER_RETRY_MS 100
#define CAN_LED_RECOVER_OFF_MS 200 // SPI_debug LED goes dark this long after each recovery (visible blink)

/* Velocity (disabled for now) -----------------------------------------------*/
//#define CPR_ENC (1000*4)         // TIM3 encoder, the motor's only encoder
//#define RPM_PERIOD_MS 50

/* CubeMX handles (defined in main.c) ----------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;

/* Shared state (defined in lb_peripherals.c) --------------------------------*/
extern volatile uint16_t adc_buf[2];
extern volatile bool CAN_checker;
extern volatile uint32_t can_init_attempts;
extern volatile uint32_t last_cmd_tick;

/* Functions -----------------------------------------------------------------*/
// CAN
void CAN_Send_QuadFrame(void);
void CAN_Heartbeat(void);
void CAN_PWMInterrupt(void);
void CAN_ProcessRx(void);
void CAN_FlushRx(void);
void CAN_ConfigFilters(void);

// motor and limit switches
void motor_stop(void);
void motor_set(uint8_t dir, uint16_t pwm);
uint8_t dir_blocked(uint8_t dir);
void limit_poll(void);

// misc
void delay_us(uint16_t us);
//void quad_rpm_update(void);

#endif /* __LB_PERIPHERALS_H */
