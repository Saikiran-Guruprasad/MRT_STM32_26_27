
#ifndef WHEEL_BOARD_CONFIG_H
#define WHEEL_BOARD_CONFIG_H

#define BOARD_PLACEHOLDER 1     /* not in the generated header */

#define BOARD_NAME "br"
#define CONFIG_HASH (0x091b)
#define PROTOCOL_VERSION (3)
#define NODE_ID (3)
#define ID_SHIFT (5)
#define BITRATE (500000)
#define COMMAND_TIMEOUT_MS (200)
#define BOARD_PERIOD_MS (10)
#define RESTARTED_HOLD_MS (1000)
#define REPLY_DEADLINE_MS (200)
#define WATCHDOG_TIMEOUT_MS (500)
#define MAGNET_LOST_MS (200)    /* no AS5600 reading for this long: magnet lost */
#define MOTORS_RAW_MAX (1000)
#define DRIVE_COUNTS_PER_MOTOR_REV (28.0f)  /* firmware's value: 28 counts per motor turn (x4) */
#define DRIVE_GEAR_RATIO (377.22f)          /* firmware's value: (1 + 46/17)^4 * 2 motor turns per wheel turn */

/* motor 1 = steering, motor 2 = drive */
#define MOTOR1_SENSORS_TYPE (12)
#define MOTOR1_SENSORS_LENGTH (8)
#define MOTOR2_SENSORS_TYPE (13)
#define MOTOR2_SENSORS_LENGTH (8)
#define MOTORS_TYPE (9)
#define MOTORS_LENGTH (5)
#define HEARTBEAT_TYPE (2)
#define HEARTBEAT_LENGTH (2)
#define HEARTBEAT_REPLY_TYPE (6)
#define HEARTBEAT_REPLY_LENGTH (8)

/* sent when a value is not available, ROS reads these as NaN */
#define MAGNET_INVALID (0xFFFF)
#define RATE_INVALID (-32768)

#define STATE_BIT_RESTARTED (0)
#define STATE_BIT_LIMIT_LEFT (1)
#define STATE_BIT_LIMIT_RIGHT (2)
#define STATE_BIT_STEER_CUT (3)
#define STATE_BIT_MAGNET_LOST (4)
#define STATE_BIT_MOTORS_TIMED_OUT (5)

#define CHIP_STM32F401CCU 1
#define CRYSTAL_HZ (8000000)
#define INVERT_DRIVE_MOTOR 0
#define INVERT_STEER_MOTOR 0
#define INVERT_STEER_SENSOR 0
/* rad: the angle read with the wheel straight. Zero calibration of 2026-12-13:
 * mag_zero_offset = 2148 AS5600 counts: wrap_pi(2148 * 2 pi / 4096) */
#define STEER_ZERO (-2.988195f)

#endif
