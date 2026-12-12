/* PLACEHOLDER - REPLACE WITH THE GENERATED HEADER.
 *
 * On rover_2027 core-reorg the ROS side writes this file from configs/ (can/classes/wheel.yaml,
 * can/nodes.yaml, boards/<wheel>.yaml):
 *     ros2 run rover_configs write_board_header bl <this project>/Core/Inc
 * (it refuses while values in configs/ are still to_be_confirmed). Until then this placeholder keeps
 * the project building with the same macro names. Its CONFIG_HASH does not match the YAML, so ROS
 * reports the board "flashed with another configuration" (not ready) until the generated file is here.
 * Values below reproduce the firmware's previous behaviour (no inversion, currents invalid), except
 * the steering zero and the steering filter, which come from wheel_calib_BL.txt (2026-12-11) and
 * are also in configs/boards/bl.yaml, so the generated header carries the same numbers.
 */
#ifndef WHEEL_BOARD_CONFIG_H
#define WHEEL_BOARD_CONFIG_H

#define BOARD_PLACEHOLDER 1     /* not in the generated header */

#define BOARD_NAME "bl"
#define CONFIG_HASH (0x99f7)
#define PROTOCOL_VERSION (1)
#define NODE_ID (4)
#define ID_SHIFT (5)
#define BITRATE (500000)
#define COMMAND_TIMEOUT_MS (200)
#define BOARD_PERIOD_MS (20)
#define RESTARTED_HOLD_MS (1000)
#define REPLY_DEADLINE_MS (200)
#define WATCHDOG_TIMEOUT_MS (500)
#define MOTORS_RAW_MAX (1000)
#define DRIVE_COUNTS_PER_MOTOR_REV (28.0f)  /* firmware's value: 28 counts per motor turn (x4) */
#define DRIVE_GEAR_RATIO (377.22f)          /* firmware's value: (1 + 46/17)^4 * 2 motor turns per wheel turn */

#define SENSORS_TYPE (4)
#define SENSORS_LENGTH (8)
#define MOTORS_TYPE (9)
#define MOTORS_LENGTH (5)
#define HEARTBEAT_TYPE (2)
#define HEARTBEAT_LENGTH (2)
#define HEARTBEAT_REPLY_TYPE (6)
#define HEARTBEAT_REPLY_LENGTH (8)
#define LIMIT_TYPE (10)
#define LIMIT_LENGTH (2)
#define SENSORS_STEER_ANGLE_INVALID (-32768)

#define STATE_BIT_RESTARTED (0)
#define STATE_BIT_LIMIT_LEFT (1)
#define STATE_BIT_LIMIT_RIGHT (2)
#define STATE_BIT_STEER_CUT (3)
#define STATE_BIT_FILTER_FAULT (4)
#define STATE_BIT_MOTORS_TIMED_OUT (5)

#define CHIP_STM32F411CEU 1
#define CRYSTAL_HZ (8000000)
#define INVERT_DRIVE_MOTOR 0
#define INVERT_STEER_MOTOR 0
#define INVERT_DRIVE_ENCODER 0
#define INVERT_STEER_SENSOR 0
/* rad: the angle read with the wheel straight. wheel_calib_BL.txt ENCODER_ZERO_RAW_COUNTS = 3292
 * (mean 289.355 deg, std 0.312 deg): wrap_pi(3292 * 2 pi / 4096) */
#define STEER_ZERO (-1.233321f)
/* steering filter noise, AS5600 count units (steer_filter.h). Only R_MAG and R_GYRO come from
 * wheel_calib_BL.txt; Q and R_QUAD are kept from the previous BL code (the file's 0.00 for them
 * is intentional and not used). */
#define STEER_FILTER_Q_THETA (424.97f)
#define STEER_FILTER_Q_OMEGA (4249.72f)
#define STEER_FILTER_R_MAG (12.56f)
#define STEER_FILTER_R_GYRO (0.96f)
#define STEER_FILTER_R_QUAD (1.0f)
#define DRIVE_CURRENT_OFFSET (0.0f)     /* raw ADC counts */
#define DRIVE_CURRENT_SCALE (0.0f)      /* A per count; 0 here = not calibrated, sent as invalid */
#define STEER_CURRENT_OFFSET (0.0f)
#define STEER_CURRENT_SCALE (0.0f)
#define LIMIT_SWAP 0
#define LIMIT_NORMALLY_CLOSED 0

#endif
