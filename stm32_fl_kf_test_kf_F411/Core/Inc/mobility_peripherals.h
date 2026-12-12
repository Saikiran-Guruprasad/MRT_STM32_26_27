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
/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * BNO055 register map additions - GYR_DATA_X (== ANG_VEL, kept for
 * compatibility with the rest of this file) is 1 of 3 gyro axes; Y and
 * Z follow it sequentially (2 bytes each). ACC_DATA is the raw
 * (non-fused) 3-axis accelerometer, also 2 bytes/axis, sequential. */
#define GYR_DATA_YZ 0x16   // Y, Z gyro axes - 4 bytes (X is ANG_VEL=0x14, already read)
#define ACC_DATA 0x08      // X, Y, Z accelerometer axes - 6 bytes

#define BNO_CHIP_ID_REG 0x00
#define BNO_CHIP_ID 0xA0
#define BNO_PAGE_ID_REG 0x07
#define BNO_OPR_MODE_REG 0x3D
#define BNO_MODE_CONFIG 0x00
#define BNO_MODE_NDOF 0x0C

#define I2C_SEQ_PERIOD_MS 10    // one AS5600 + BNO055 read sequence every 10 ms = 100Hz sensor sampling -
                                 // already satisfies the "increase sensor sampling to 100 Hz" ask
                                 // (2026-12-10, later) as-is, no change needed here - see i2c_poll().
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

/* NEW for wheel_node_test (KF-on-STM32 test) - unused msg-type bits in
 * the existing 5-bit scheme, chosen not to collide with anything above.
 * The OLD frames (MOTOR_DATA/SENSOR_DATA/SENSORS_CHECK/etc.) are
 * UNCHANGED - same IDs, same byte layout - so the existing rpi5-side CAN
 * bridge keeps working for them unmodified. These two are purely
 * additive: FUSED_DATA is new telemetry the old bridge doesn't know
 * about yet (see wheel_node_test's own ROS package for how it's read);
 * ZERO_CAL is a new command FROM the rpi5 (see mobility_kf_notes.md /
 * wheel_node_test/track.md for the full writeup of why the KF - and so
 * its zero-reference calibration - now lives here instead of on the rpi5). */
#define FUSED_DATA 0b01011
/* CHANGED (autocal_kf_test_F411_now, 2026-12-10): ZERO_CAL is a bare
 * trigger again - 0 data bytes, no payload (the 1-byte orientation
 * ('l'/'r') added 2026-12-09 is REMOVED - the user corrected the limit
 * switch geometry to a fixed, symmetric +-135 degrees from zero for
 * EVERY wheel, so there is no longer any per-mounting distinction to
 * carry - see the limit-switch comment further below and track.md).
 * Resets ekf_theta to 0 at the CURRENT physical position (the operator
 * is assumed to be physically AT the true zero when sending this), and
 * persists the result to flash (calib_flash.h) immediately, so it
 * survives a power cycle without needing anything else (see
 * CAL_AWAITING_MANUAL_ZERO/CAL_ZEROED_FRESH below) - a later boot then
 * reports theta correctly relative to this stored zero immediately
 * (no automatic motion - see CAL_DONE_FROM_FLASH below). */
#define ZERO_CAL 0b01100
/* NEW (2026-12-04): runtime EKF_Q_* and EKF_R_* override, mirroring
 * ZERO_CAL's own pattern (one more unused msg-type bit, no bridge
 * changes needed - see wheel_node_test_fixed's track.md). Payload:
 * data0 = parameter index, data1-4 = the new value as a raw
 * little-endian float32 (both the STM32 and the rpi5 are
 * little-endian, so this is a plain memcpy on both ends - no
 * byte-swapping needed). See ekf_tune() / CAN_ProcessRx().
 *
 * Indices: 0=Q_THETA, 1=Q_OMEGA, 2=R_MAG, 3=R_GYRO, 4=R_QUAD (all
 * floats - the actual Q/R value). NEW (2026-12-05): 5=mag_trust,
 * 6=gyro_trust, 7=quad_trust (treated as booleans - nonzero=trusted,
 * 0.0=untrusted - see ekf_update_mag()/ekf_update_gyro()'s own
 * comments for why this is a clean SKIP of that measurement's update,
 * NOT setting its R to 0, which would mean the OPPOSITE - infinite
 * trust). Index 7 reuses the existing ekf_quad_fusion_enabled flag
 * directly. NEW (wheel_node_test_kf_F401, ported from F411): 8 =
 * gyro_axis_select (0=X,1=Y,2=Z), 9 = ekf_gyro_accel_alpha (the
 * gyro/accel complementary-filter blend weight).
 *
 * CHANGED (2026-12-10, later): indices 0-4 (the actual Q/R values, NOT
 * the trust flags/axis-select/alpha) now ALSO persist to flash
 * (calib_flash.h), so a tuned value survives a reset/power cycle, same
 * as the zero reference already did - requested explicitly by the
 * user. Only takes effect once a zero reference is already known this
 * boot (cal_have_zero) - there is no valid flash record to pair a
 * tuned value with otherwise, same precondition HARMONICS_SWEEP_CTRL
 * already has (CAL_FAIL_NOT_ZEROED). Does NOT write flash on every
 * single CAN frame (see CAL_TUNE_FLASH_DEBOUNCE_MS below) - a live
 * tuning session (many `ros2 param set` nudges, or
 * stationary_variance_calibration.py's 3 back-to-back sends) collapses
 * into ONE flash erase/write after things go quiet, not one per frame
 * - see cal_save_flash_record()/cal_poll() in mobility_peripherals.c. */
#define TUNE_EKF 0b01101
/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * runtime wheel-identity change - "a terminal command to change FL to
 * FR, BR etc." Payload: data0 = new node id (0=RPI,1=FR,2=FL,3=BR,
 * 4=BL). Safe because the MCP2515's own RX masks are all-zero (accept
 * everything - see CANSPI_Initialize() in CANSPI.c) - ALL filtering is
 * already done in software by comparing rx.frame.id against this
 * file's own arbitration-id variables, so changing identity only ever
 * means recomputing those variables (recompute_arbitration_ids()),
 * never touching MCP2515 hardware filter registers. */
#define SET_WHEEL_ID 0b01110
/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * diagnostic-only telemetry (not an EKF input) - the SELECTED raw gyro
 * axis (unfused), the two accelerometer axes used for the gyro/accel
 * complementary filter's tilt computation, and the final fused rate
 * that actually feeds ekf_update_gyro(). See fuse_gyro_accel_rate()'s
 * own comment in mobility_peripherals.c for the full math + the
 * physical caveat on when this fusion can/can't help. */
#define IMU_DIAG 0b01111

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09): boot-time calibration
 * status telemetry - see cal_poll()/CAN_Send_CalibStatus() in
 * mobility_peripherals.c and track.md for the full design. Sent on
 * every calibration state transition, and periodically thereafter
 * (piggybacked on CAN_TX_PERIOD_MS), so the rpi5 can see what happened
 * at boot even though it took no part in it (it may not even be
 * powered on at the time).
 * Payload: data0=CalState (plain byte), data1=CalFailReason,
 * data2-5=harmonics fit domain coverage (raw AS5600-count units,
 * float32 LE, 0 if no harmonics fit is valid yet - see
 * cal_live_coeffs_valid), data6-7=fit RMSE (raw-count units,
 * fixed-point *10 int16 LE, likewise 0 if not yet valid). */
#define CALIB_STATUS 0b10000
/* NEW (autocal_kf_test_F411_now, 2026-12-09): starts/stops the on-chip
 * harmonics-bias sweep - see cal_poll()'s CAL_HARMONICS_SWEEPING state
 * and track.md for the full design. Replaces the old autonomous
 * dual-switch-homing sweep: the OPERATOR now manually jogs the wheel
 * via joystick through the full mechanical range (one continuous pass,
 * ideally switch to switch) while the firmware only WATCHES (raw_mag,
 * quad-derived ground truth) - no motor control, no limit-switch
 * dependency at all, matching ZERO_CAL's own "operator does the
 * positioning" philosophy. Requires a zero reference to already be
 * known this boot (either a flash warm start or a ZERO_CAL already
 * sent this session) - ignored otherwise, see CAL_FAIL_NOT_ZEROED.
 * Payload: data0 = 0 (START, resets the accumulator and begins
 * sampling at the wheel's CURRENT position) or 1 (STOP, solves the fit
 * and - if it succeeds - saves it to flash alongside the existing zero
 * reference). */
#define HARMONICS_SWEEP_CTRL 0b10001

#define MAKE_ARBITRATION_ID(node, msg) (((node) << 5) | (msg))

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS 500 // 2 Hz telemetry - UNCHANGED, see FUSED_TX_PERIOD_MS below for the new frame
#define FUSED_TX_PERIOD_MS 10 // CHANGED (2026-12-10, later) - 100 Hz, up from 20 Hz (50ms), requested
                               // explicitly ("increase kf frequency to 100 Hz"). The new fused-state
                               // frame isn't bottlenecked by the old 2Hz choice (that was a firmware
                               // #define, not a bus/sensor limit - see mobility_kf_notes.md) and now
                               // matches I2C_SEQ_PERIOD_MS's own 100Hz sensor-sampling rate above, so
                               // every new mag/gyro sample gets telemetered essentially immediately
                               // instead of up to 40ms late. NOT yet experimentally verified not to
                               // overload the CAN bus/MCP2515 TX buffer at this rate - see track.md.
#define CMD_TTL_MS 200 // both motors stop if no PWM command (for either motor) arrives within this time
#define BUSOFF_CHECK_PERIOD_MS 200

#define DEBOUNCE_TIME 20 //in ms

/* EKF (2-state: theta, omega - steering angle only, PLUS an optional
 * quad update - see EKF_QUAD_COUNTS_PER_REV/ekf_update_quad() below)
 * - constants are a direct, unit-rescaled port of rover_mobility's
 * ExplicitController (explicit_steer.py) defaults, NOT yet
 * experimentally tuned on real hardware - see track.md's tuning
 * procedure before trusting these for anything but "does it run".
 *
 * NEW (2026-12-04): EKF_Q_* and EKF_R_* below are now the STARTING values
 * only - the actual values used by ekf_predict()/ekf_update_mag()/
 * ekf_update_gyro() are the runtime variables ekf_q_theta/ekf_q_omega/
 * ekf_r_mag/ekf_r_gyro (see ekf_init(), which seeds them from these
 * defines, and TUNE_EKF above, which overrides them live without a
 * reflash - mirrors ZERO_CAL's "runtime override via CAN, no bridge
 * changes" pattern, see track.md). */
#define EKF_COUNTS_PER_REV 4096.0f          // AS5600's native 12-bit range, NOT rover_mobility's 8-bit count space
#define EKF_T_MOTOR 0.15f                    // steering motor time constant (s) - ported as-is from params.yaml
#define EKF_RAD_TO_COUNT2 ((EKF_COUNTS_PER_REV / 6.283185307f) * (EKF_COUNTS_PER_REV / 6.283185307f))
#define EKF_Q_THETA_DEFAULT (0.001f * EKF_RAD_TO_COUNT2)   // process noise, theta - ported from steer_q_diag[0]
#define EKF_Q_OMEGA_DEFAULT (0.01f  * EKF_RAD_TO_COUNT2)   // process noise, omega - ported from steer_q_diag[1]
#define EKF_R_MAG_DEFAULT   (0.05f  * EKF_RAD_TO_COUNT2)   // AS5600 measurement noise - ported from steer_r_diag[0]
#define EKF_R_GYRO_DEFAULT  (0.01f  * EKF_RAD_TO_COUNT2)   // BNO055 gyro measurement noise - ported from steer_r_diag[2]
#define EKF_P_INIT 1000.0f                   // initial covariance (both diag entries) - deliberately generous
#define EKF_PREDICT_DT_MAX_S 0.05f            // clamp: a gap bigger than this (I2C recovery, debugger
                                               // halt) is treated as a stall, not a real elapsed time -
                                               // guards against a huge, spurious covariance blow-up

/* NEW (2026-12-04): quad (steering motor's own TIM3 quadrature encoder,
 * `enc1_count`) as a THIRD scalar update, H=[1,0] same shape as mag -
 * see ekf_update_quad() in mobility_peripherals.c for the actual math.
 *
 * EKF_QUAD_COUNTS_PER_REV (2026-12-06, MEASURED/CALCULATED, replacing
 * the old 65536.0f placeholder which was just the 16-bit TIM free-
 * running counter's own range, not a ticks-per-mechanical-revolution
 * value at all): this steering motor's own quadrature encoder outputs
 * 28 counts per MOTOR-shaft revolution (x4 quadrature decode, matches
 * TIM2/TIM3's TIM_ENCODERMODE_TI12 config in main.c), through the
 * motor's own INTERNAL 19.2:1 gearbox to the motor's OUTPUT shaft, then
 * through a SEPARATE, EXTERNAL 30:1 reduction (steering linkage/gear,
 * outside the motor) to the actual WHEEL/output-steering shaft - the
 * two gear stages are in series, so they multiply: 28 * 19.2 * 30 =
 * 16128 counts per WHEEL revolution, which is the domain
 * ekf_update_quad() needs (ticks per one full rotation of the SAME
 * shaft the AS5600 measures).
 * CHANGED (2026-12-08, twice): first (wrongly) replaced the internal
 * 19.2:1 with the external 30:1 as if they were alternatives (537.6 ->
 * 840) - corrected here to COMPOUND them instead (840 -> 16128), since
 * they're two separate gear stages in series, not two measurements of
 * the same one - see track.md.
 * Fusion is now ON by default (ekf_quad_fusion_enabled=true, set in
 * ekf_init()) since this is a measured value, not a guess - see
 * track.md's 2026-12-06 entry.
 *
 * BUG FIX (found 2026-12-10/autocal_kf_test_F411_final, via an
 * independent Claude session's diagnosis, confirmed by reading the
 * code): TIM3's hardware Period was still 65535 (the 16-bit counter's
 * own default max, see MX_TIM3_Init() in main.c) - NOT a multiple of
 * EKF_QUAD_COUNTS_PER_REV. 65536 mod 16128 = 1024 ticks = 260 AS5600
 * counts = ~22.9deg - every time the raw TIM3 counter wrapped
 * (0<->65535), ekf_update_quad()'s derived angle jumped by that
 * amount, and since quad fuses into theta on EVERY main-loop
 * iteration (thousands/sec, dominating over mag's much slower per-
 * I2C-read rate), theta would follow the wrong value until mag
 * eventually dragged it back. This was a real, live bug affecting
 * quad fusion in ALL modes (not just the now-removed CAL_HOMING) -
 * see track.md. Fixed by setting TIM3's Period to 16127 instead (see
 * MX_TIM3_Init()/main.c and the .ioc file) - the raw counter now spans
 * exactly one wheel revolution (0..16127, 16128 values) with no
 * modulo mismatch anywhere downstream. */
#define EKF_QUAD_COUNTS_PER_REV 16128.0f      // 28 CPR (motor shaft, x4 quad) * 19.2:1 internal gearbox * 30:1 external gear
#define EKF_R_QUAD_DEFAULT (0.1f * EKF_RAD_TO_COUNT2)  // starting measurement noise - retune per track.md's tuning procedure
/* NEW (2026-12-07): ekf_update_quad()'s stall guard - see its own
 * comment. Chosen generously (the main loop calls this thousands of
 * times/sec, so even a slow real rotation ticks well within this) -
 * only meant to catch a genuinely frozen/disconnected encoder, not to
 * be a tight real-time deadline. */
#define EKF_QUAD_STALL_TIMEOUT_MS 3000

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * gyro/accelerometer complementary filter for the angular-rate
 * measurement fed to the EKF - see fuse_gyro_accel_rate() in
 * mobility_peripherals.c. alpha close to 1.0 = trust the (more
 * responsive, but drift-prone) gyro almost entirely; this is the
 * sensible default until the physical mounting is confirmed to
 * actually give the accelerometer term useful information (see that
 * function's own caveat). */
#define EKF_GYRO_ACCEL_ALPHA_DEFAULT 0.98f

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09, corrected 2026-12-10,
 * CAL_HOMING removed again 2026-12-10/autocal_kf_test_F411_final):
 * boot-time calibration is entirely human-driven, no autonomous motor
 * control anywhere - see cal_poll()'s own comment in
 * mobility_peripherals.c for the full, current design. Zero reference:
 * a ONE-TIME, human-eyeballed joystick positioning + ZERO_CAL command
 * (persisted to flash so every later boot warm-starts from it, even
 * with no rpi up - see CAL_AWAITING_MANUAL_ZERO/CAL_DONE_FROM_FLASH
 * below - the wheel's reported theta is correct immediately on boot;
 * it does NOT physically move itself back to zero - the operator does
 * that by hand with the joystick if it's not already there). Harmonics
 * bias: also human-driven (HARMONICS_SWEEP_CTRL start/stop while the
 * operator manually jogs the wheel with the joystick) - the firmware
 * only ever WATCHES (raw_mag, quad-derived ground truth) during this,
 * never commands the motor itself. CAL_BOOT_DELAY_MS is still a real
 * ~5s-after-boot gate (gated inside cal_poll() itself, not a blocking
 * HAL_Delay() - see that function's own comment for why) - it exists so
 * sensors have settled and at least one valid AS5600 reading exists
 * before even ATTEMPTING the flash-record warm start.
 *
 * REMOVED (2026-12-10/autocal_kf_test_F411_final): an earlier
 * CAL_HOMING state briefly drove the motor automatically on boot to
 * return to the stored zero. Removed per the user's explicit decision
 * - the zero-calibration method and the EKF itself are correct, and
 * CAL_HOMING added motor-driving complexity (and interacted badly with
 * the main loop's own CMD_TTL watchdog, which stopped the motor again
 * moments after CAL_HOMING set it - see track.md) for a feature that
 * wasn't actually needed: the operator just jogs the wheel back by
 * hand if it isn't already at the stored position - no different from
 * any other teleop motion. See track.md's removal entry for the full
 * story, including a separately-confirmed, unrelated TIM3-period bug
 * that was corrupting quad fusion (now fixed - see EKF_QUAD_COUNTS_PER_REV
 * above).
 *
 * The two limit switches are still physically real and still enforced
 * by dir_blocked()/motor_set() as a drive-time safety interlock
 * (completely unrelated to calibration, untouched by any of this) - 270
 * degrees apart (measured), fixed/symmetric at -135/+135 degrees from
 * zero for every wheel regardless of mounting side - purely
 * informational/for-plotting, never read by any calibration code path.
 *
 * CAL_MIN_COVERAGE_COUNTS is deliberately NOT the 300/360 degree
 * default calibration/harmonics_bias.py's domain_coverage_deg() check
 * uses off-board: this rig's own two switches are only 270 degrees
 * apart (measured), so 300 degrees is physically unreachable even for
 * a careful manual sweep between them, and would fail every single
 * attempt. 250 degrees gives ~20 degrees of margin below the real 270
 * degree max while still catching a sweep that covered far too little
 * (e.g. the operator barely moved the stick before stopping it). */
#define CAL_BOOT_DELAY_MS        5000   // literal "5 seconds after boot" - gated inside cal_poll(), see its comment
#define CAL_SAMPLE_PERIOD_MS     10     // one harmonic-fit sample at roughly this cadence during CAL_HARMONICS_SWEEPING
#define CAL_HARMONIC_ORDER       2      // fixed at compile time - matches calibration/harmonics_bias.py's own default
#define CAL_NUM_COEFFS           (2 * CAL_HARMONIC_ORDER + 1)  // a0,a1,b1,a2,b2 = 5
#define CAL_MIN_COVERAGE_COUNTS  (EKF_COUNTS_PER_REV * 250.0f / 360.0f)  // see the comment block above

// NEW (2026-12-10, later) - how long TUNE_EKF (indices 0-4 only) waits for things to go quiet
// before actually writing flash - see TUNE_EKF's own comment above and cal_save_flash_record()/
// cal_poll() in mobility_peripherals.c. Chosen to comfortably coalesce a burst of several
// `ros2 param set` nudges, or stationary_variance_calibration.py's 3 back-to-back sends, into
// ONE flash erase/write - not tied to any real-time requirement, just "long enough to not write
// flash once per CAN frame during an interactive tuning session".
#define CAL_TUNE_FLASH_DEBOUNCE_MS 2000

/* Types ---------------------------------------------------------------------*/
typedef enum {
    I2C_IDLE,
    I2C_AS_STATUS,
    I2C_AS_ANGLE,
    I2C_BNO_STATUS,
    I2C_BNO_ANGVEL,     // gyro X axis (ANG_VEL=0x14) - unchanged
    I2C_BNO_GYRO_YZ,    // NEW - gyro Y,Z axes
    I2C_BNO_ACCEL       // NEW - accelerometer X,Y,Z axes
} I2C_SeqState;

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09; CAL_HOMING/
 * CAL_HOMING_FAILED removed again 2026-12-10/autocal_kf_test_F411_final):
 * calibration states - see cal_poll()'s own comment above/in the .c
 * file. Zero and harmonics are both entirely human-driven (see
 * ZERO_CAL/HARMONICS_SWEEP_CTRL above) - nothing in this firmware ever
 * drives the motor on its own. */
typedef enum {
    CAL_IDLE,                   // waiting out CAL_BOOT_DELAY_MS / a valid first AS5600 reading
    CAL_AWAITING_MANUAL_ZERO,   // no valid flash record found - sitting at an arbitrary theta=0, no
                                 // motion, needs one manual ZERO_CAL before theta means anything
    CAL_DONE_FROM_FLASH,        // valid flash record found at boot - warm-started, theta reporting
                                 // correctly immediately (harmonics may or may not be valid too - see
                                 // cal_live_coeffs_valid); the wheel itself stays wherever it physically
                                 // is - no automatic motion
    CAL_ZEROED_FRESH,           // a manual ZERO_CAL was just received this boot - zero known
    CAL_HARMONICS_SWEEPING,     // HARMONICS_SWEEP_CTRL=START received - accumulating samples while
                                 // the operator manually jogs the wheel via joystick
    CAL_HARMONICS_DONE,         // HARMONICS_SWEEP_CTRL=STOP received and the fit succeeded - coeffs
                                 // valid and saved to flash alongside the existing zero reference
    CAL_HARMONICS_FAILED,       // HARMONICS_SWEEP_CTRL=STOP received but the fit failed - see
                                 // CalFailReason; zero reference (if any) is untouched either way
} CalState;

typedef enum {
    CAL_FAIL_NONE,
    CAL_FAIL_RANGE_TOO_SMALL,   // harmonics sweep stopped, but swept coverage is implausibly small
                                 // (e.g. the operator barely moved the stick) - see CAL_MIN_COVERAGE_COUNTS
    CAL_FAIL_SOLVE_SINGULAR,    // the 5x5 least-squares solve hit a near-zero pivot (degenerate sweep)
    CAL_FAIL_NOT_ZEROED,        // HARMONICS_SWEEP_CTRL=START received before any zero reference was
                                 // known this boot (no flash record AND no ZERO_CAL yet) - ignored
} CalFailReason;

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

/* EKF state - volatile so it's visible in Live Expressions during bring-up/
 * tuning (see track.md). theta/omega are in raw AS5600 12-bit units
 * (counts, counts/sec) - converted to degrees only for UART debug/CAN
 * display, never internally (same "stay in the sensor's native unit
 * space throughout" rule rover_mobility's own explicit_steer.py follows,
 * deliberately avoiding finding #5's degrees/counts mixing bug in this
 * new port). */
extern volatile float ekf_theta, ekf_omega;
extern volatile float ekf_P11, ekf_P12, ekf_P22;
extern volatile uint32_t ekf_mag_zero_offset;   // raw AS5600 units, set by ZERO_CAL
// NEW (2026-12-04): runtime-tunable Q/R (see TUNE_EKF above) and the
// optional quad update's own state (see EKF_QUAD_COUNTS_PER_REV above).
extern volatile float ekf_q_theta, ekf_q_omega, ekf_r_mag, ekf_r_gyro, ekf_r_quad;
extern volatile bool ekf_quad_fusion_enabled;
extern volatile bool ekf_quad_stalled;  // NEW (2026-12-07) - diagnostic, see ekf_update_quad()
extern volatile int32_t ekf_quad_zero_offset;   // raw TIM3 counter units, set by ZERO_CAL
// NEW (2026-12-05): per-sensor trust-to-zero (see TUNE_EKF indices 5/6 above).
extern volatile bool ekf_mag_trust, ekf_gyro_trust;

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * "keep terminal commands to change imu axis used for data going in
 * the kf" - which BNO055 gyro axis (0=X,1=Y,2=Z) is used as the
 * steering axis's own angular rate. Default 0 (X) matches this
 * firmware's ORIGINAL, unmodified behavior. See fuse_gyro_accel_rate()
 * for how the OTHER two axes get used (accelerometer tilt). */
extern volatile uint8_t gyro_axis_select;
// gyro/accelerometer complementary filter weight - see fuse_gyro_accel_rate().
extern volatile float ekf_gyro_accel_alpha;
// diagnostic-only telemetry (see IMU_DIAG above) - never fed back into any EKF math themselves.
extern volatile float raw_gyro_counts_per_s;        // SELECTED axis, raw (unfused)
extern volatile float fused_imu_rate_counts_per_s;  // gyro+accel complementary-filtered - what actually feeds ekf_update_gyro()
extern volatile float accel_axis_a_raw, accel_axis_b_raw;
// "a terminal command to change FL to FR, BR etc." - see SET_WHEEL_ID above.
extern volatile uint8_t current_node_id;

/* CHANGED (autocal_kf_test_F411_now, 2026-12-09, orientation removed
 * 2026-12-10): boot-time calibration state - see cal_poll() in
 * mobility_peripherals.c. Volatile for Live Expressions during bring-up
 * (same reason ekf_theta etc. above are), and read by
 * CAN_Send_CalibStatus(). cal_last_rmse/cal_last_coverage are raw
 * AS5600-count units, from the most recently successful harmonics fit
 * (fresh or flash-loaded) - 0 until one exists. */
extern volatile CalState cal_state;
extern volatile CalFailReason cal_fail_reason;
extern volatile float cal_last_rmse;
extern volatile float cal_last_coverage;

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
void CAN_Send_FusedData(void);
void CAN_Send_ImuDiag(void);  // NEW - see IMU_DIAG above
void CAN_Send_CalibStatus(void);  // NEW (autocal_kf_test_F411_now) - see CALIB_STATUS above
void CAN_PWMInterrupt(void);
void CAN_Heartbeat(void);
void CAN_ProcessRx(void);
void recompute_arbitration_ids(void);  // NEW - see SET_WHEEL_ID above / current_node_id

// EKF (2-state: theta, omega) - see the EKF_* defines above
void ekf_init(void);
void ekf_predict(void);
void ekf_update_mag(uint16_t raw_angle_12bit);
void ekf_update_gyro(float raw_omega_counts_per_sec);
void ekf_update_quad(uint16_t raw_quad_count);  // NEW - no-op unless ekf_quad_fusion_enabled
void ekf_zero_calibrate(void);  // CHANGED (autocal_kf_test_F411_now, orientation param removed 2026-12-10) - see ZERO_CAL above
void ekf_tune(uint8_t param_index, float new_value);  // NEW - see TUNE_EKF above
float fuse_gyro_accel_rate(float gyro_raw_counts_per_s, float dt_s);  // NEW - see TUNE_EKF indices 8/9

// boot-time calibration (NEW/CHANGED, autocal_kf_test_F411_now) - see cal_poll()'s own
// comment in mobility_peripherals.c for the full design.
void cal_poll(void);  // call every main-loop iteration, same pattern as ekf_predict()
void cal_harmonics_sweep_start(void);  // NEW - HARMONICS_SWEEP_CTRL data0=0, see CAN_ProcessRx()
void cal_harmonics_sweep_stop(void);   // NEW - HARMONICS_SWEEP_CTRL data0=1, see CAN_ProcessRx()

// motors / limit switches
void motors_stop(void);
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm);
void limit_poll(void);

// misc
void delay_us(uint16_t us);
float vel(uint16_t curr_count);

#endif /* __MOBILITY_PERIPHERALS_H */
