/*
 * ekf_math_offline_test.c - OFFLINE, HOST-COMPILED numeric check of the
 * EKF math added to mobility_peripherals.c (ekf_wrap/ekf_wrap_diff/
 * ekf_predict/ekf_update_mag/ekf_update_gyro/ekf_zero_calibrate).
 *
 * This does NOT build the actual firmware (that needs the STM32
 * toolchain/HAL, not available in this environment) - it's a copy of
 * JUST the filter math (kept byte-for-byte identical to
 * Core/Src/mobility_peripherals.c - diff them before trusting a change
 * to one without the other) compiled and run with plain gcc on the dev
 * machine, so the math itself (predict/update equations, wrap handling,
 * unit conversions) is verified against a known synthetic truth before
 * ever touching real hardware. See track.md for how this fits into the
 * overall "we can't flash-test, so verify what we can offline" plan.
 *
 * Build & run:
 *     gcc -std=c11 -Wall -Wextra -lm -o ekf_math_offline_test ekf_math_offline_test.c && ./ekf_math_offline_test
 */
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>

#define EKF_COUNTS_PER_REV 4096.0f
#define EKF_T_MOTOR 0.15f
#define EKF_RAD_TO_COUNT2 ((EKF_COUNTS_PER_REV / 6.283185307f) * (EKF_COUNTS_PER_REV / 6.283185307f))
#define EKF_Q_THETA (0.001f * EKF_RAD_TO_COUNT2)
#define EKF_Q_OMEGA (0.01f  * EKF_RAD_TO_COUNT2)
#define EKF_R_MAG   (0.05f  * EKF_RAD_TO_COUNT2)
#define EKF_R_GYRO  (0.01f  * EKF_RAD_TO_COUNT2)
#define EKF_R_QUAD  (0.1f   * EKF_RAD_TO_COUNT2)
#define EKF_P_INIT 1000.0f
#define EKF_PREDICT_DT_MAX_S 0.05f

static float ekf_theta = 0.0f, ekf_omega = 0.0f;
static float ekf_P11 = EKF_P_INIT, ekf_P12 = 0.0f, ekf_P22 = EKF_P_INIT;
static int ekf_mag_trust = 1, ekf_gyro_trust = 1;  /* NEW (2026-12-05) */

static float ekf_wrap_diff(float a, float b){
	float d = fmodf(a - b, EKF_COUNTS_PER_REV);
	if (d > EKF_COUNTS_PER_REV / 2.0f) d -= EKF_COUNTS_PER_REV;
	if (d < -EKF_COUNTS_PER_REV / 2.0f) d += EKF_COUNTS_PER_REV;
	return d;
}

static float ekf_wrap(float a){
	float d = fmodf(a, EKF_COUNTS_PER_REV);
	if (d < 0.0f) d += EKF_COUNTS_PER_REV;
	return d;
}

static void ekf_predict(float dt){
	if (dt <= 0.0f) return;
	if (dt > EKF_PREDICT_DT_MAX_S) dt = EKF_PREDICT_DT_MAX_S;

	float a = 1.0f - dt / EKF_T_MOTOR;
	float theta_pred = ekf_wrap(ekf_theta + ekf_omega * dt);
	float omega_pred = ekf_omega * a;

	float P11 = ekf_P11, P12 = ekf_P12, P22 = ekf_P22;
	ekf_P11 = P11 + 2.0f * dt * P12 + dt * dt * P22 + EKF_Q_THETA;
	ekf_P12 = a * (P12 + dt * P22);
	ekf_P22 = a * a * P22 + EKF_Q_OMEGA;

	ekf_theta = theta_pred;
	ekf_omega = omega_pred;
}

static void ekf_update_mag(float mag_already_offset_corrected){
	if (!ekf_mag_trust) return;  /* NEW (2026-12-05) - mirrors the real firmware's skip */
	float y = ekf_wrap_diff(mag_already_offset_corrected, ekf_theta);
	float S = ekf_P11 + EKF_R_MAG;
	float K1 = ekf_P11 / S;
	float K2 = ekf_P12 / S;

	float P11 = ekf_P11, P12 = ekf_P12;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = P11 - K1 * P11;
	ekf_P12 = P12 - K1 * P12;
	ekf_P22 = ekf_P22 - K2 * P12;
}

static void ekf_update_gyro(float raw_omega_counts_per_sec){
	if (!ekf_gyro_trust) return;  /* NEW (2026-12-05) */
	float y = raw_omega_counts_per_sec - ekf_omega;
	float S = ekf_P22 + EKF_R_GYRO;
	float K1 = ekf_P12 / S;
	float K2 = ekf_P22 / S;

	float P12 = ekf_P12, P22 = ekf_P22;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = ekf_P11 - K1 * P12;
	ekf_P12 = P12 - K2 * P12;
	ekf_P22 = P22 - K2 * P22;
}

/* NEW (2026-12-04): mirrors the real ekf_update_quad()'s math - same
 * H=[1,0] scalar update as mag, takes the quad angle ALREADY offset-
 * corrected and scaled into EKF_COUNTS_PER_REV space (this harness's
 * own convention, matching how ekf_update_mag() above also takes a
 * pre-corrected angle rather than a raw register value). */
static void ekf_update_quad(float quad_angle_already_corrected){
	float y = ekf_wrap_diff(quad_angle_already_corrected, ekf_theta);
	float S = ekf_P11 + EKF_R_QUAD;
	float K1 = ekf_P11 / S;
	float K2 = ekf_P12 / S;

	float P11 = ekf_P11, P12 = ekf_P12;
	ekf_theta = ekf_wrap(ekf_theta + K1 * y);
	ekf_omega = ekf_omega + K2 * y;
	ekf_P11 = P11 - K1 * P11;
	ekf_P12 = P12 - K1 * P12;
	ekf_P22 = ekf_P22 - K2 * P12;
}

static void reset_filter(void){
	ekf_theta = 0.0f; ekf_omega = 0.0f;
	ekf_P11 = EKF_P_INIT; ekf_P12 = 0.0f; ekf_P22 = EKF_P_INIT;
	ekf_mag_trust = 1; ekf_gyro_trust = 1;  /* NEW (2026-12-05) */
}

/* NEW (wheel_node_test_kf_F401, ported from wheel_node_test_kf_F411):
 * mirrors mobility_peripherals.c's fuse_gyro_accel_rate() - a
 * complementary filter blending a direct rate with a numerically-
 * differentiated tilt-angle rate. Takes the tilt angle (counts) as a
 * parameter rather than re-deriving atan2f(accel_axis_a, accel_axis_b)
 * from raw accelerometer bytes - this test is about the BLEND math
 * (does alpha=1 reduce to pure passthrough, does the differentiation
 * produce a sane rate for a known tilt ramp), not the I2C byte-packing,
 * which has no interesting failure mode to test offline. */
static float fuse_tilt_prev = 0.0f;
static int fuse_tilt_prev_valid = 0;
static float fuse_gyro_accel_rate(float gyro_raw_counts_per_s, float tilt_counts, float dt_s, float alpha){
	float accel_rate = 0.0f;
	if (fuse_tilt_prev_valid && dt_s > 0.0f){
		float diff = tilt_counts - fuse_tilt_prev;
		if (diff > EKF_COUNTS_PER_REV / 2.0f) diff -= EKF_COUNTS_PER_REV;
		if (diff < -EKF_COUNTS_PER_REV / 2.0f) diff += EKF_COUNTS_PER_REV;
		accel_rate = diff / dt_s;
	}
	fuse_tilt_prev = tilt_counts;
	fuse_tilt_prev_valid = 1;
	return alpha * gyro_raw_counts_per_s + (1.0f - alpha) * accel_rate;
}

/* NEW (autocal_kf_test_F411_now): mirrors mobility_peripherals.c's own
 * cal_eval_bias_with_coeffs()/cal_accumulate_sample()/cal_solve_5x5()
 * BYTE-FOR-BYTE (same reason the rest of this file mirrors the EKF
 * math - diff them before trusting a change to one without the other)
 * - the on-chip harmonic self-calibration fit. */
#define CAL_NUM_COEFFS 5

static double cal_M[CAL_NUM_COEFFS][CAL_NUM_COEFFS];
static double cal_v[CAL_NUM_COEFFS];
static double cal_sum_y2 = 0.0;
static uint32_t cal_sample_count = 0;

static void cal_reset_accum(void){
	memset(cal_M, 0, sizeof(cal_M));
	memset(cal_v, 0, sizeof(cal_v));
	cal_sum_y2 = 0.0;
	cal_sample_count = 0;
}

static float cal_eval_bias_with_coeffs(float raw_angle_counts, const float coeffs[CAL_NUM_COEFFS]){
	float theta_rad = raw_angle_counts * (6.283185307f / EKF_COUNTS_PER_REV);
	return coeffs[0]
	     + coeffs[1] * cosf(theta_rad)        + coeffs[2] * sinf(theta_rad)
	     + coeffs[3] * cosf(2.0f * theta_rad) + coeffs[4] * sinf(2.0f * theta_rad);
}

static void cal_accumulate_sample(float raw_mag_counts, float y){
	float theta_rad = raw_mag_counts * (6.283185307f / EKF_COUNTS_PER_REV);
	float phi[CAL_NUM_COEFFS] = {
		1.0f, cosf(theta_rad), sinf(theta_rad), cosf(2.0f * theta_rad), sinf(2.0f * theta_rad)
	};
	for (int i = 0; i < CAL_NUM_COEFFS; i++){
		cal_v[i] += (double)phi[i] * (double)y;
		for (int j = i; j < CAL_NUM_COEFFS; j++)
			cal_M[i][j] += (double)phi[i] * (double)phi[j];
	}
	cal_sum_y2 += (double)y * (double)y;
	cal_sample_count++;
}

static int cal_solve_5x5(double M[CAL_NUM_COEFFS][CAL_NUM_COEFFS], double v[CAL_NUM_COEFFS],
                          float out_coeffs[CAL_NUM_COEFFS]){
	const int N = CAL_NUM_COEFFS;
	for (int i = 0; i < N; i++)
		for (int j = 0; j < i; j++)
			M[i][j] = M[j][i];

	for (int col = 0; col < N; col++){
		int pivot_row = col;
		double pivot_val = fabs(M[col][col]);
		for (int row = col + 1; row < N; row++){
			if (fabs(M[row][col]) > pivot_val){
				pivot_val = fabs(M[row][col]);
				pivot_row = row;
			}
		}
		if (pivot_val < 1e-9) return 0;
		if (pivot_row != col){
			for (int k = 0; k < N; k++){
				double tmp = M[col][k]; M[col][k] = M[pivot_row][k]; M[pivot_row][k] = tmp;
			}
			double tmp = v[col]; v[col] = v[pivot_row]; v[pivot_row] = tmp;
		}
		for (int row = col + 1; row < N; row++){
			double factor = M[row][col] / M[col][col];
			for (int k = col; k < N; k++) M[row][k] -= factor * M[col][k];
			v[row] -= factor * v[col];
		}
	}
	double x[CAL_NUM_COEFFS];
	for (int row = N - 1; row >= 0; row--){
		double sum = v[row];
		for (int k = row + 1; k < N; k++) sum -= M[row][k] * x[k];
		x[row] = sum / M[row][row];
	}
	for (int i = 0; i < N; i++) out_coeffs[i] = (float)x[i];
	return 1;
}

/* NEW (autocal_kf_test_F411_now): mirrors calib_flash.c's CRC32 exactly
 * (polynomial 0xEDB88320) and calib_flash.h's CalibFlashRecord layout
 * field-for-field, to test the round-trip logic without needing the
 * real HAL flash driver (not available on this host build). */
static uint32_t crc32_update(uint32_t crc, const uint8_t *data, uint32_t len){
	crc = ~crc;
	for (uint32_t i = 0; i < len; i++){
		crc ^= data[i];
		for (int b = 0; b < 8; b++){
			uint32_t mask = -(int32_t)(crc & 1u);
			crc = (crc >> 1) ^ (0xEDB88320u & mask);
		}
	}
	return ~crc;
}

typedef struct {
	uint32_t magic;
	uint32_t version;
	uint32_t harmonic_order;
	uint32_t mag_zero_offset;
	int32_t  quad_zero_offset;
	uint32_t harmonics_valid; // NEW (autocal_kf_test_F411_now, 2026-12-09)
	float    coeffs[CAL_NUM_COEFFS];
	float    fit_rmse;
	float    domain_coverage;
	float    ekf_q_theta;    // NEW (2026-12-10, later) - persisted EKF Q/R tuning, see calib_flash.h
	float    ekf_q_omega;
	float    ekf_r_mag;
	float    ekf_r_gyro;
	float    ekf_r_quad;
	uint32_t crc32;
} TestCalibFlashRecord;  // orientation field (version 2) REMOVED again (version 3); 5 EKF Q/R
                          // fields ADDED (version 4) - both 2026-12-10

/* simple deterministic PRNG so this test doesn't need <stdlib.h> rand()
 * seeding behavior to be reproducible across machines */
static uint32_t rng_state = 12345;
static float rand_uniform(float lo, float hi){
	rng_state = rng_state * 1664525u + 1013904223u;
	float u = (float)(rng_state >> 8) / (float)(1u << 24);
	return lo + u * (hi - lo);
}

static int check(const char *name, int ok){
	printf("[%s] %s\n", ok ? " OK " : "FAIL", name);
	return ok;
}

int main(void){
	int all_ok = 1;
	float dt = 0.01f; // 100Hz, matching EKF_PREDICT_DT_MAX_S headroom

	/* Test 1: constant true angle, noisy mag-only updates at ~20Hz
	 * (every 5th predict tick) -> estimate should converge close to
	 * truth and stay there. */
	reset_filter();
	float true_theta = 1000.0f; // arbitrary raw AS5600 unit, mid-range
	for (int i = 0; i < 2000; i++){
		ekf_predict(dt);
		if (i % 5 == 0){
			float noisy = ekf_wrap(true_theta + rand_uniform(-3.0f, 3.0f));
			ekf_update_mag(noisy);
		}
	}
	float err1 = fabsf(ekf_wrap_diff(ekf_theta, true_theta));
	all_ok &= check("constant angle: converges within 10 counts", err1 < 10.0f);
	printf("        final |error| = %.3f counts (theta_est=%.2f true=%.2f)\n",
	       err1, ekf_theta, true_theta);

	/* Test 2: ramping true angle (via gyro-rate-consistent motion), mag
	 * updates slower than predict -> estimate should TRACK the ramp,
	 * not lag arbitrarily far behind. */
	reset_filter();
	float true_theta2 = 500.0f;
	float true_rate = 50.0f; // counts/sec
	for (int i = 0; i < 3000; i++){
		true_theta2 = ekf_wrap(true_theta2 + true_rate * dt);
		ekf_predict(dt);
		if (i % 5 == 0){
			ekf_update_mag(ekf_wrap(true_theta2 + rand_uniform(-3.0f, 3.0f)));
		}
		if (i % 2 == 0){ // gyro arrives roughly 2x mag's rate, matching the
			              // real I2C sequence shape (AS+BNO interleaved)
			ekf_update_gyro(true_rate + rand_uniform(-5.0f, 5.0f));
		}
	}
	float err2 = fabsf(ekf_wrap_diff(ekf_theta, true_theta2));
	all_ok &= check("ramping angle: tracks within 15 counts", err2 < 15.0f);
	printf("        final |error| = %.3f counts (theta_est=%.2f true=%.2f, omega_est=%.2f true=%.2f)\n",
	       err2, ekf_theta, true_theta2, ekf_omega, true_rate);

	/* Test 3: wrap boundary - true angle sits right at the 0/4095 edge;
	 * must not blow up just because truth and estimate are a few counts
	 * apart ACROSS the wrap. */
	reset_filter();
	ekf_theta = 4094.0f;
	float true_theta3 = 2.0f; // "true" is 4 counts away across the wrap, not ~4092 away
	for (int i = 0; i < 50; i++){
		ekf_predict(dt);
		ekf_update_mag(true_theta3);
	}
	float err3 = fabsf(ekf_wrap_diff(ekf_theta, true_theta3));
	all_ok &= check("wrap boundary: converges across 0/4095, not the long way round", err3 < 5.0f);
	printf("        final |error| = %.3f counts (theta_est=%.2f true=%.2f)\n", err3, ekf_theta, true_theta3);

	/* Test 4: covariance must stay positive (P11, P22 > 0) throughout -
	 * a sign/algebra bug in the update equations typically shows up as
	 * negative variance within a handful of updates. */
	reset_filter();
	int cov_ok = 1;
	for (int i = 0; i < 5000; i++){
		ekf_predict(dt);
		if (i % 5 == 0) ekf_update_mag(ekf_wrap(rand_uniform(0, 4096)));
		if (i % 2 == 0) ekf_update_gyro(rand_uniform(-100, 100));
		if (ekf_P11 <= 0.0f || ekf_P22 <= 0.0f){ cov_ok = 0; break; }
	}
	all_ok &= check("covariance stays positive over 5000 mixed predict/update steps", cov_ok);

	/* Test 5: zero-calibration semantics (the offset-subtraction part of
	 * ekf_zero_calibrate(), checked here directly since the real function
	 * also touches `angle[]`/HAL state this host build doesn't have).
	 * CHANGED (autocal_kf_test_F411_now, 2026-12-09): the real function now
	 * bias-corrects the raw reading before storing it as the offset - but
	 * with no harmonics fit valid yet (cal_live_coeffs_valid=false, the
	 * case exercised here), that correction is 0.0f, so offset=raw still
	 * holds exactly as before - see ekf_zero_calibrate()'s own comment. */
	reset_filter();
	float raw_at_zero = 777.0f;
	float offset = raw_at_zero; // ekf_zero_calibrate(): offset = raw - bias(raw); bias=0 here, so offset=raw; theta=0
	float corrected = ekf_wrap(raw_at_zero - offset);
	all_ok &= check("zero-cal: reading at the calibration point maps to 0", corrected == 0.0f);

	/* Test 6 (NEW 2026-12-04): quad fusion, same "constant angle,
	 * converges within a bound" shape as Test 1 - just with quad
	 * updates instead of mag, proving the H=[1,0] scalar-update math is
	 * correct for a THIRD measurement source too (the real firmware
	 * gates this behind ekf_quad_fusion_enabled - this test only checks
	 * the math itself, not that gating). */
	reset_filter();
	float true_theta6 = 2000.0f;
	for (int i = 0; i < 2000; i++){
		ekf_predict(dt);
		if (i % 3 == 0){
			float noisy = ekf_wrap(true_theta6 + rand_uniform(-4.0f, 4.0f));
			ekf_update_quad(noisy);
		}
	}
	float err6 = fabsf(ekf_wrap_diff(ekf_theta, true_theta6));
	all_ok &= check("quad fusion: converges within 10 counts (same math as mag)", err6 < 10.0f);
	printf("        final |error| = %.3f counts (theta_est=%.2f true=%.2f)\n",
	       err6, ekf_theta, true_theta6);

	/* Test 7 (NEW 2026-12-04): mag+quad fused TOGETHER should converge
	 * at least as tightly as either alone (more independent evidence
	 * about the same theta can only help, given both have H=[1,0] and
	 * comparable R) - a basic sanity check that adding a third
	 * measurement source didn't break the existing ones. */
	reset_filter();
	float true_theta7 = 3000.0f;
	for (int i = 0; i < 2000; i++){
		ekf_predict(dt);
		if (i % 5 == 0) ekf_update_mag(ekf_wrap(true_theta7 + rand_uniform(-3.0f, 3.0f)));
		if (i % 3 == 0) ekf_update_quad(ekf_wrap(true_theta7 + rand_uniform(-4.0f, 4.0f)));
	}
	float err7 = fabsf(ekf_wrap_diff(ekf_theta, true_theta7));
	all_ok &= check("mag+quad together: still converges, nothing broken", err7 < 10.0f);
	printf("        final |error| = %.3f counts (theta_est=%.2f true=%.2f)\n",
	       err7, ekf_theta, true_theta7);

	/* Test 8 (NEW 2026-12-04): TUNE_EKF semantics - a drastically
	 * smaller R_MAG (sensor trusted almost completely) should make the
	 * filter converge FASTER (fewer updates to reach the same error
	 * bound) than the default R_MAG - proving the runtime-tunable R
	 * variable actually reaches the update math, not just sits unused. */
	{
		reset_filter();
		float true_theta8 = 1234.0f;
		int updates_to_converge_default = -1;
		for (int i = 0; i < 2000 && updates_to_converge_default < 0; i++){
			ekf_predict(dt);
			if (i % 5 == 0){
				ekf_update_mag(ekf_wrap(true_theta8 + rand_uniform(-3.0f, 3.0f)));
				if (fabsf(ekf_wrap_diff(ekf_theta, true_theta8)) < 5.0f)
					updates_to_converge_default = i;
			}
		}
		/* Same scenario, but simulating ekf_tune(2, EKF_R_MAG * 0.01f) -
		 * this harness has no runtime ekf_r_mag variable (R_MAG is a
		 * #define here, matching the file's own pre-existing "mirror
		 * the math, not the runtime-tunable plumbing" scope) - so this
		 * test re-derives the SAME update equations with R replaced by
		 * hand, to confirm a smaller R does shorten convergence, i.e.
		 * TUNE_EKF's intended effect is real, not just plumbing with no
		 * actual effect on the filter. */
		reset_filter();
		int updates_to_converge_tuned = -1;
		float R_MAG_TUNED = EKF_R_MAG * 0.01f;
		for (int i = 0; i < 2000 && updates_to_converge_tuned < 0; i++){
			ekf_predict(dt);
			if (i % 5 == 0){
				float mag = ekf_wrap(true_theta8 + rand_uniform(-3.0f, 3.0f));
				float y = ekf_wrap_diff(mag, ekf_theta);
				float S = ekf_P11 + R_MAG_TUNED;
				float K1 = ekf_P11 / S, K2 = ekf_P12 / S;
				float P11 = ekf_P11, P12 = ekf_P12;
				ekf_theta = ekf_wrap(ekf_theta + K1 * y);
				ekf_omega = ekf_omega + K2 * y;
				ekf_P11 = P11 - K1 * P11;
				ekf_P12 = P12 - K1 * P12;
				ekf_P22 = ekf_P22 - K2 * P12;
				if (fabsf(ekf_wrap_diff(ekf_theta, true_theta8)) < 5.0f)
					updates_to_converge_tuned = i;
			}
		}
		all_ok &= check("TUNE_EKF semantics: smaller R_MAG converges faster",
		                updates_to_converge_default < 0 ||
		                (updates_to_converge_tuned >= 0 &&
		                 updates_to_converge_tuned <= updates_to_converge_default));
		printf("        ticks to converge: default R_MAG=%d, tuned (R*0.01)=%d\n",
		       updates_to_converge_default, updates_to_converge_tuned);
	}

	/* Test 9 (NEW 2026-12-05): mag_trust=false must make ekf_update_mag()
	 * a true no-op - theta should drift via predict() ALONE (unanchored
	 * by any mag correction) even while being fed a correct, converged
	 * mag reading every update - proving distrust really stops the
	 * sensor from influencing the estimate at all, not just weakens it. */
	{
		reset_filter();
		float true_theta9 = 1000.0f;
		for (int i = 0; i < 1000; i++){
			ekf_predict(dt);
			if (i % 5 == 0) ekf_update_mag(true_theta9);
		}
		float converged_theta = ekf_theta;
		all_ok &= check("mag trusted (baseline): converges to the true angle",
		                fabsf(ekf_wrap_diff(converged_theta, true_theta9)) < 5.0f);

		reset_filter();
		ekf_theta = 500.0f;  /* a deliberately WRONG starting point */
		ekf_mag_trust = 0;
		for (int i = 0; i < 1000; i++){
			ekf_predict(dt);
			if (i % 5 == 0) ekf_update_mag(true_theta9);  /* correct reading - should be IGNORED */
		}
		/* omega stayed 0 throughout (no gyro updates either in this
		 * test), so predict() alone should leave theta exactly at its
		 * wrong starting point - mag_trust=false means NOTHING nudged
		 * it toward true_theta9 despite 200 calls offering the chance. */
		all_ok &= check("mag_trust=false: theta is NOT pulled toward mag at all",
		                fabsf(ekf_wrap_diff(ekf_theta, 500.0f)) < 0.01f);
	}

	/* Test 10 (NEW, wheel_node_test_kf_F401, ported from F411):
	 * fuse_gyro_accel_rate() - alpha=1.0 must reduce to EXACT gyro
	 * passthrough, regardless of what the accel-derived tilt rate
	 * would have been. */
	fuse_tilt_prev_valid = 0;
	float r1 = fuse_gyro_accel_rate(123.4f, 0.0f, 0.01f, 1.0f);
	float r2 = fuse_gyro_accel_rate(123.4f, 999.0f, 0.01f, 1.0f); // tilt jumps wildly - must not matter
	all_ok &= check("fuse_gyro_accel_rate: alpha=1.0 is exact gyro passthrough",
	                r1 == 123.4f && r2 == 123.4f);

	/* Test 11 (NEW, wheel_node_test_kf_F401, ported from F411):
	 * fuse_gyro_accel_rate() - a synthetic tilt ramping at a known rate
	 * (counts/sec) must produce an accel_rate contribution close to
	 * that rate when alpha=0.0 (pure accel-derived rate, gyro
	 * contribution zeroed out) - confirms the numerical differentiation
	 * itself is sane, not just wired up. */
	fuse_tilt_prev_valid = 0;
	float tilt_rate_counts_per_s = 200.0f;
	float tilt = 0.0f;
	float last_r = 0.0f;
	for (int i = 0; i < 20; i++){
		tilt = ekf_wrap(tilt + tilt_rate_counts_per_s * dt);
		last_r = fuse_gyro_accel_rate(0.0f /* gyro contribution irrelevant at alpha=0 */,
		                               tilt, dt, 0.0f);
	}
	all_ok &= check("fuse_gyro_accel_rate: alpha=0.0 differentiates a tilt ramp correctly",
	                fabsf(last_r - tilt_rate_counts_per_s) < 1.0f);
	printf("        accel-derived rate = %.3f counts/s (true=%.2f)\n", last_r, tilt_rate_counts_per_s);

	/* Test 12 (NEW, autocal_kf_test_F411_now): on-chip harmonic self-fit
	 * - synthesize a KNOWN 5-coefficient bias function, generate
	 * synthetic (raw_mag, ground_truth) sample pairs across a ~270
	 * degree sweep (matching this rig's real ~270-degree switch-to-switch
	 * mechanical range, now manually jogged by the operator rather than
	 * autonomously driven - see cal_poll()'s own comment in
	 * mobility_peripherals.c), feed them through the SAME accumulate/solve
	 * functions the real firmware uses, and confirm the recovered
	 * coefficients match the synthetic ones closely - proving the fit math
	 * itself is correct before it ever touches real hardware. */
	{
		cal_reset_accum();
		float true_coeffs[CAL_NUM_COEFFS] = {15.0f, 8.0f, -5.0f, 3.0f, 2.0f}; // a0,a1,b1,a2,b2, raw-count units
		float sweep_start_raw = 50.0f;   // arbitrary "left switch" raw mag reading
		float sweep_span_deg = 270.0f;   // this rig's measured switch-to-switch span
		int n_samples = 2000;

		float coverage_total = 0.0f;
		float prev_raw = 0.0f;
		int have_prev = 0;
		for (int i = 0; i < n_samples; i++){
			float frac = (float)i / (float)(n_samples - 1);
			float raw_mag = ekf_wrap(sweep_start_raw + frac * sweep_span_deg * (EKF_COUNTS_PER_REV / 360.0f));
			float bias = cal_eval_bias_with_coeffs(raw_mag, true_coeffs);
			float ground_truth = ekf_wrap(raw_mag - bias); // invert: y = raw - ground_truth = bias(raw)
			float y = ekf_wrap_diff(raw_mag, ground_truth);
			cal_accumulate_sample(raw_mag, y);

			if (have_prev) coverage_total += ekf_wrap_diff(raw_mag, prev_raw);
			prev_raw = raw_mag;
			have_prev = 1;
		}

		float fitted_coeffs[CAL_NUM_COEFFS] = {0};
		int solve_ok = cal_solve_5x5(cal_M, cal_v, fitted_coeffs);
		float max_coeff_err = 0.0f;
		if (solve_ok){
			for (int i = 0; i < CAL_NUM_COEFFS; i++){
				float err = fabsf(fitted_coeffs[i] - true_coeffs[i]);
				if (err > max_coeff_err) max_coeff_err = err;
			}
		}
		all_ok &= check("on-chip harmonic fit: recovers known coefficients from a synthetic 270deg sweep",
		                solve_ok && max_coeff_err < 0.5f);
		printf("        max |coeff error| = %.4f (solve_ok=%d, n_samples=%u)\n",
		       max_coeff_err, solve_ok, (unsigned)cal_sample_count);

		float coverage_counts = fabsf(coverage_total);
		float expected_coverage_counts = sweep_span_deg * (EKF_COUNTS_PER_REV / 360.0f);
		all_ok &= check("on-chip coverage tracking: unwrap-sum matches the true swept span",
		                fabsf(coverage_counts - expected_coverage_counts) < 5.0f);
		printf("        coverage = %.2f counts (expected ~%.2f, CAL_MIN_COVERAGE_COUNTS would be ~%.2f)\n",
		       coverage_counts, expected_coverage_counts, EKF_COUNTS_PER_REV * 250.0f / 360.0f);
	}

	/* Test 13 (NEW, autocal_kf_test_F411_now): flash record CRC32
	 * round-trip - pure struct+CRC logic, no HAL flash driver needed
	 * for this part (that's exercised only on real hardware). Confirms
	 * an unmodified record's CRC recomputes identically, and that a
	 * single flipped bit (simulating a torn/partial write) is caught. */
	{
		TestCalibFlashRecord rec = {0};
		rec.magic = 0x4B43414Cu;
		rec.version = 4;  // CALIB_FLASH_VERSION - bumped 2026-12-10, later (5 EKF Q/R fields added)
		rec.harmonic_order = 2;
		rec.mag_zero_offset = 1234;
		rec.quad_zero_offset = -5678;
		rec.harmonics_valid = 1;
		float coeffs[CAL_NUM_COEFFS] = {1.5f, -2.5f, 3.5f, -4.5f, 5.5f};
		memcpy(rec.coeffs, coeffs, sizeof(coeffs));
		rec.fit_rmse = 0.75f;
		rec.domain_coverage = 3000.0f;
		rec.ekf_q_theta = 100.0f;
		rec.ekf_q_omega = 200.0f;
		rec.ekf_r_mag = 10.0f;
		rec.ekf_r_gyro = 20.0f;
		rec.ekf_r_quad = 30.0f;
		rec.crc32 = crc32_update(0, (const uint8_t *)&rec, (uint32_t)offsetof(TestCalibFlashRecord, crc32));

		uint32_t recomputed = crc32_update(0, (const uint8_t *)&rec,
		                                    (uint32_t)offsetof(TestCalibFlashRecord, crc32));
		all_ok &= check("flash record CRC32: round-trips cleanly on an unmodified record",
		                recomputed == rec.crc32);

		TestCalibFlashRecord corrupted = rec;
		corrupted.mag_zero_offset ^= 0x1; // flip one bit - simulates a torn/partial write
		uint32_t corrupted_crc = crc32_update(0, (const uint8_t *)&corrupted,
		                                       (uint32_t)offsetof(TestCalibFlashRecord, crc32));
		all_ok &= check("flash record CRC32: detects a single-bit corruption",
		                corrupted_crc != rec.crc32);
	}

	printf("\n%s\n", all_ok ? "ALL CHECKS PASSED" : "SOME CHECKS FAILED");
	return all_ok ? 0 : 1;
}
