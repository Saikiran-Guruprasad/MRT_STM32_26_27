/**
  * @file    steer_filter.c
  * @brief   Steering angle filter, see steer_filter.h.
  *
  * Model (per predict step of dt seconds, dt measured, at most once per ms):
  *     theta' = theta + omega * dt          omega' = omega * (1 - dt / T_MOTOR)
  * Measurements, each a scalar update the moment it arrives:
  *     magnet -> theta (H = [1 0]), gyro -> omega (H = [0 1]), quad -> theta (H = [1 0]).
  * Same equations as the KF test rig's ekf_predict / ekf_update_mag / ekf_update_gyro /
  * ekf_update_quad. Differences, each a fix found while porting:
  *  - quad is fused once per predict step (at most 1 kHz), not on every main-loop pass: the same
  *    reading fused thousands of times between two predicts counts as thousands of independent
  *    measurements and shrinks its variance to nothing, so the magnet would stop counting;
  *  - the 16-bit TIM3 counter is unwrapped here, so its 65536 wrap (not a multiple of 16128)
  *    never jumps the angle; the test rig changed TIM3's period in CubeMX for that instead;
  *  - the filter starts from the first magnet reading (the rig started at 0 and waited 5 s);
  *  - quad is anchored to the magnet and re-anchored when they drift apart (slip, wrong sign);
  *  - a long loss of the magnet, or a non-finite value, restarts the filter.
  */
#include "steer_filter.h"
#include <math.h>
#include <string.h>

#define STEER_FILTER_P_INIT 1000.0f  // starting rate variance, (count/s)^2, as the test rig
#define TWO_PI 6.283185307f
#define PI_F 3.14159265f

// a in 0..4096
static float wrap_counts(float a){
	float d = fmodf(a, STEER_MAG_COUNTS_PER_REV);
	if (d < 0.0f) d += STEER_MAG_COUNTS_PER_REV;
	return d;
}

// shortest a - b on the circle, -2048..2048
static float wrap_diff(float a, float b){
	float d = fmodf(a - b, STEER_MAG_COUNTS_PER_REV);
	if (d > STEER_MAG_COUNTS_PER_REV / 2.0f) d -= STEER_MAG_COUNTS_PER_REV;
	if (d < -STEER_MAG_COUNTS_PER_REV / 2.0f) d += STEER_MAG_COUNTS_PER_REV;
	return d;
}

static void restart(SteerFilter *f){
	f->started = false;
	f->quad_anchored = false;
}

// any non-finite value restarts the filter; the next magnet reading seeds it again
static void check_finite(SteerFilter *f){
	if (isfinite(f->theta) && isfinite(f->omega) && isfinite(f->p11) && isfinite(f->p12)
	    && isfinite(f->p22)) return;
	restart(f);
	f->resets++;
}

// quad's angle in counts, 0..4096
static float quad_angle(const SteerFilter *f){
	float ticks = (float)(f->quad_ticks - f->quad_zero);
	return wrap_counts(ticks * (STEER_MAG_COUNTS_PER_REV / STEER_QUAD_COUNTS_PER_REV));
}

// set quad_zero so quad reads `angle` (counts) at the current count
static void anchor_quad(SteerFilter *f, float angle){
	float ticks = angle * (STEER_QUAD_COUNTS_PER_REV / STEER_MAG_COUNTS_PER_REV);
	f->quad_zero = f->quad_ticks - (int32_t)(ticks + 0.5f);
	f->quad_anchored = true;
}

// scalar update of theta (H = [1 0]): innovation y, variance r
static void update_theta(SteerFilter *f, float y, float r){
	float s = f->p11 + r;
	if (!(s > 0.0f)) return;
	float k1 = f->p11 / s;
	float k2 = f->p12 / s;
	float p11 = f->p11, p12 = f->p12;
	f->theta = wrap_counts(f->theta + k1 * y);
	f->omega = f->omega + k2 * y;
	f->p11 = p11 - k1 * p11;
	f->p12 = p12 - k1 * p12;
	f->p22 = f->p22 - k2 * p12;
	check_finite(f);
}

void steer_filter_init(SteerFilter *f, const SteerFilterNoise *noise){
	memset(f, 0, sizeof(*f));
	f->noise = *noise;
	// a variance of 0 means infinite trust; keep every measurement variance above 0
	if (!(f->noise.r_mag > 0.0f)) f->noise.r_mag = 1.0f;
	if (!(f->noise.r_gyro > 0.0f)) f->noise.r_gyro = 1.0f;
	if (!(f->noise.r_quad > 0.0f)) f->noise.r_quad = 1.0f;
}

static void predict(SteerFilter *f, float dt){
	float a = 1.0f - dt / STEER_FILTER_T_MOTOR;
	float p11 = f->p11, p12 = f->p12, p22 = f->p22;
	f->theta = wrap_counts(f->theta + f->omega * dt);
	f->omega = f->omega * a;
	f->p11 = p11 + 2.0f * dt * p12 + dt * dt * p22 + f->noise.q_theta;
	f->p12 = a * (p12 + dt * p22);
	f->p22 = a * a * p22 + f->noise.q_omega;
	check_finite(f);
}

static void update_quad(SteerFilter *f, uint32_t now_ms){
	if (!f->quad_anchored) anchor_quad(f, f->theta);
	if (now_ms - f->quad_moved_ms >= STEER_FILTER_QUAD_STALL_MS) return; // still, or encoder lost
	update_theta(f, wrap_diff(quad_angle(f), f->theta), f->noise.r_quad);
}

void steer_filter_step(SteerFilter *f, uint32_t now_ms, uint16_t quad_raw){
	// unwrap the counter: the int16 difference keeps a 0 <-> 65535 wrap a small step
	if (!f->quad_seen){
		f->quad_seen = true;
		f->quad_moved_ms = now_ms;
	} else if (quad_raw != f->quad_raw){
		f->quad_ticks += (int16_t)(uint16_t)(quad_raw - f->quad_raw);
		f->quad_moved_ms = now_ms;
	}
	f->quad_raw = quad_raw;

	if (!f->started){
		f->predict_ms = now_ms;
		return;
	}
	if (now_ms - f->mag_ms > STEER_FILTER_MAG_TIMEOUT_MS){
		restart(f); // magnet lost: the next reading seeds the filter again
		return;
	}
	if (now_ms == f->predict_ms) return; // at most one step per ms
	float dt = (float)(now_ms - f->predict_ms) / 1000.0f;
	f->predict_ms = now_ms;
	if (dt > STEER_FILTER_DT_MAX_S) dt = STEER_FILTER_DT_MAX_S;
	predict(f, dt);
	if (f->started) update_quad(f, now_ms);
}

void steer_filter_mag(SteerFilter *f, uint16_t raw_angle, uint32_t now_ms){
	float mag = (float)(raw_angle & 0x0FFF);
	f->mag_ms = now_ms;
	if (!f->started){
		f->started = true;
		f->theta = mag;
		f->omega = 0.0f;
		f->p11 = f->noise.r_mag;
		f->p12 = 0.0f;
		f->p22 = STEER_FILTER_P_INIT;
		f->predict_ms = now_ms;
		if (f->quad_seen) anchor_quad(f, mag);
		return;
	}
	if (f->quad_anchored && fabsf(wrap_diff(quad_angle(f), mag)) > STEER_FILTER_SLIP_COUNTS){
		anchor_quad(f, mag);
		f->slips++;
		f->slip_ms = now_ms ? now_ms : 1u;
	}
	update_theta(f, wrap_diff(mag, f->theta), f->noise.r_mag);
}

void steer_filter_gyro(SteerFilter *f, float rate_counts_per_s){
	if (!f->started || !isfinite(rate_counts_per_s)) return;
	float s = f->p22 + f->noise.r_gyro;
	if (!(s > 0.0f)) return;
	float y = rate_counts_per_s - f->omega;
	float k1 = f->p12 / s;
	float k2 = f->p22 / s;
	float p12 = f->p12, p22 = f->p22;
	f->theta = wrap_counts(f->theta + k1 * y);
	f->omega = f->omega + k2 * y;
	f->p11 = f->p11 - k1 * p12;
	f->p12 = p12 - k2 * p12;
	f->p22 = p22 - k2 * p22;
	check_finite(f);
}

bool steer_filter_valid(const SteerFilter *f, uint32_t now_ms){
	return f->started && now_ms - f->mag_ms <= STEER_FILTER_MAG_TIMEOUT_MS;
}

bool steer_filter_fault(const SteerFilter *f, uint32_t now_ms){
	if (!steer_filter_valid(f, now_ms)) return true;
	return f->slip_ms != 0u && now_ms - f->slip_ms < STEER_FILTER_SLIP_HOLD_MS;
}

float steer_filter_angle_rad(const SteerFilter *f){
	float a = f->theta * (TWO_PI / STEER_MAG_COUNTS_PER_REV);
	if (a > PI_F) a -= TWO_PI;
	return a;
}
