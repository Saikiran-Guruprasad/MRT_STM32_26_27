/**
  * @file    steer_filter.h
  * @brief   Steering angle filter: a 2-state Kalman filter (angle, rate) that fuses the AS5600
  *          magnetic angle, the BNO055 gyro rate and the steering motor's quadrature encoder.
  *
  * Ported from the KF test rig (autocal_kf_test_F401_final, mobility_peripherals.c ekf_*): the same
  * model, the same three scalar updates and the same units, so the values measured with its
  * calibration/wheel_hardcode_calibration.py (wheel_calib_<WHEEL>.txt) apply unchanged. Left out
  * on purpose (test rig only): flash storage, the ZERO_CAL / TUNE_EKF / SET_WHEEL_ID / harmonics
  * CAN commands, and the gyro/accelerometer blend. The steering zero and the noise values are
  * compile-time constants of each board (board_config.h).
  *
  * Units: the angle is in raw AS5600 counts (0..4095 = one turn), the rate in counts/s. The filter
  * tracks the raw, un-zeroed sensor angle; the steering zero (STEER_ZERO) is taken off only when
  * the angle is sent, exactly as before the filter existed.
  *
  * No HAL: the caller passes the time in ms and the raw readings, so the file also builds and runs
  * on a PC (steer_filter_host_test.c in the project folder, outside the firmware build).
  *
  * Example (mobility_peripherals.c):
  *     static SteerFilter steer;
  *     steer_filter_init(&steer, &noise);
  *     steer_filter_mag(&steer, raw_angle, now);        // each AS5600 read, magnet detected
  *     steer_filter_gyro(&steer, rate_counts_per_s);    // each BNO055 read, fusion running
  *     steer_filter_step(&steer, now, tim3_count);      // every main-loop pass
  *     if (steer_filter_valid(&steer, now)) angle = steer_filter_angle_rad(&steer);
  */
#ifndef __STEER_FILTER_H
#define __STEER_FILTER_H

#include <stdbool.h>
#include <stdint.h>

/* Constants -----------------------------------------------------------------*/
#define STEER_MAG_COUNTS_PER_REV 4096.0f    // AS5600, 12 bit
// steering quadrature encoder (TIM3, x4): 28 counts per motor turn * 19.2:1 motor gearbox * 30:1
// steering gear = counts per steering turn (rover_description rover_motors.yaml
// encoders.steer_quad_counts_per_rev). TIM3 keeps its 16-bit period: the filter unwraps the
// counter itself, so the 65536 wrap never shows as a jump.
#define STEER_QUAD_COUNTS_PER_REV 16128.0f
#define STEER_FILTER_T_MOTOR 0.15f          // s, steering motor time constant of the rate model
#define STEER_FILTER_DT_MAX_S 0.05f         // a longer gap between predicts counts as a stall, not time
#define STEER_FILTER_MAG_TIMEOUT_MS 200u    // no magnet reading for this long: angle unknown, fault
#define STEER_FILTER_QUAD_STALL_MS 3000u    // quad counter unchanged this long: not fused (encoder lost?)
// quad and magnet disagreeing by more than this (counts, 114 = 10 deg): the encoder slipped, lost
// counts or counts the wrong way. Quad is re-anchored to the magnet and a fault is reported.
#define STEER_FILTER_SLIP_COUNTS 114.0f
#define STEER_FILTER_SLIP_HOLD_MS 1000u     // fault reported this long after a slip

/* Types ---------------------------------------------------------------------*/
// Noise values, count units, as wheel_hardcode_calibration.py reports them.
typedef struct {
    float q_theta;  // process noise of the angle per predict step, count^2
    float q_omega;  // process noise of the rate per predict step, (count/s)^2
    float r_mag;    // AS5600 variance, count^2
    float r_gyro;   // BNO055 gyro variance, (count/s)^2
    float r_quad;   // quadrature encoder variance, count^2 (never 0: 0 trusts it blindly)
} SteerFilterNoise;

typedef struct {
    SteerFilterNoise noise;
    bool started;           // seeded from a first magnet reading
    float theta;            // counts, 0..4096, raw sensor angle (not zeroed)
    float omega;            // counts/s
    float p11, p12, p22;    // covariance
    uint32_t predict_ms;    // time of the last predict
    uint32_t mag_ms;        // time of the last magnet reading
    // quadrature encoder, unwrapped from the 16-bit counter
    bool quad_seen;
    uint16_t quad_raw;      // last counter value
    int32_t quad_ticks;     // accumulated counts since boot
    int32_t quad_zero;      // quad_ticks at which quad reads the angle 0 (anchored to the magnet)
    bool quad_anchored;
    uint32_t quad_moved_ms; // last time the counter changed
    // diagnostics (debugger Live Expressions, UART)
    uint32_t slip_ms;       // time of the last slip, 0 = none
    uint32_t slips;         // quad re-anchored because it disagreed with the magnet
    uint32_t resets;        // filter restarted after a non-finite value
} SteerFilter;

/* Functions -----------------------------------------------------------------*/
void steer_filter_init(SteerFilter *f, const SteerFilterNoise *noise);
// one predict and one quad update, at most once per ms; call every main-loop pass
void steer_filter_step(SteerFilter *f, uint32_t now_ms, uint16_t quad_raw);
// an AS5600 angle (0..4095), only when the AS5600 reports its magnet; starts the filter
void steer_filter_mag(SteerFilter *f, uint16_t raw_angle, uint32_t now_ms);
// a steering rate in counts/s (BNO055 gyro), only while its fusion runs
void steer_filter_gyro(SteerFilter *f, float rate_counts_per_s);
// started and the magnet was read within STEER_FILTER_MAG_TIMEOUT_MS
bool steer_filter_valid(const SteerFilter *f, uint32_t now_ms);
// not valid, or quad slipped within STEER_FILTER_SLIP_HOLD_MS (heartbeat_reply filter_fault)
bool steer_filter_fault(const SteerFilter *f, uint32_t now_ms);
// the filtered raw angle in rad, -pi..pi (not zeroed, not inverted)
float steer_filter_angle_rad(const SteerFilter *f);

#endif /* __STEER_FILTER_H */
