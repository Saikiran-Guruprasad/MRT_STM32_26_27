/* Host test of Core/Src/steer_filter.c (not part of the firmware build: CubeIDE compiles only
 * Core/ and Drivers/). Run from this project folder:
 *     gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc steer_filter_host_test.c Core/Src/steer_filter.c -lm -o sft && ./sft
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "steer_filter.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL %s:%d: ", __FILE__, __LINE__); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

// FL's values (board_config.h)
static const SteerFilterNoise NOISE = {424.97f, 4249.72f, 1.92f, 1.05f, 1.0f};

static float wrap_diff(float a, float b){
    float d = fmodf(a - b, 4096.0f);
    if (d > 2048.0f) d -= 4096.0f;
    if (d < -2048.0f) d += 4096.0f;
    return d;
}

static uint16_t quad_of(float angle_counts, uint16_t origin){
    // quad counts for a mag angle, TIM3 style: 16-bit, wraps at 65536
    long ticks = lroundf(angle_counts * (STEER_QUAD_COUNTS_PER_REV / STEER_MAG_COUNTS_PER_REV));
    return (uint16_t)(origin + ticks);
}

static void test_starts_from_first_magnet_reading(void){
    SteerFilter f;
    steer_filter_init(&f, &NOISE);
    steer_filter_step(&f, 10, 0);
    CHECK(!steer_filter_valid(&f, 10), "valid before any magnet reading");
    CHECK(steer_filter_fault(&f, 10), "no fault before any magnet reading");
    steer_filter_mag(&f, 319, 11);
    CHECK(steer_filter_valid(&f, 11), "not valid after a magnet reading");
    CHECK(fabsf(f.theta - 319.0f) < 1e-3f, "theta %f, not seeded from the magnet", f.theta);
    CHECK(fabsf(steer_filter_angle_rad(&f) - 0.48934f) < 1e-4f, "angle %f", steer_filter_angle_rad(&f));
}

static void test_zero_variance_is_floored(void){
    SteerFilterNoise zero = NOISE;
    zero.r_quad = 0.0f;
    SteerFilter f;
    steer_filter_init(&f, &zero);
    CHECK(f.noise.r_quad > 0.0f, "r_quad 0 kept: infinite trust");
}

// wheel turning at rate counts/s from start, mag/gyro every 10 ms, step every 0.1 ms; quad origin
// close to the 16-bit wrap so the counter crosses 65535 -> 0
static float run_motion(float start, float rate, uint32_t ms, int quad_sign, uint32_t *slips, bool *ok){
    SteerFilter f;
    steer_filter_init(&f, &NOISE);
    uint16_t origin = rate > 0.0f ? 65000 : 500;  // TIM3 crosses 65535 <-> 0 either way
    float worst = 0.0f;
    srand(1);
    for (uint32_t t = 1; t <= ms; t++){
        float travel = rate * (float)t / 1000.0f;  // counts, not wrapped
        float truth = fmodf(start + travel + 40960.0f, 4096.0f);
        for (int sub = 0; sub < 10; sub++)  // the main loop runs many times per ms
            steer_filter_step(&f, t, quad_of(quad_sign * travel, origin));
        if (t % 10 == 0){
            float noise = ((float)rand() / RAND_MAX - 0.5f) * 3.0f;  // +-1.5 counts
            uint16_t raw = (uint16_t)lroundf(fmodf(truth + noise + 4096.0f, 4096.0f)) & 0x0FFF;
            steer_filter_mag(&f, raw, t);
            steer_filter_gyro(&f, rate);
        }
        if (t > 200 && steer_filter_valid(&f, t)){
            float e = fabsf(wrap_diff(f.theta, truth));
            if (e > worst) worst = e;
        }
    }
    *slips = f.slips;
    *ok = steer_filter_valid(&f, ms) && !steer_filter_fault(&f, ms);
    return worst;
}

static void test_tracks_motion_through_both_wraps(void){
    uint32_t slips; bool ok;
    // 4000 -> past 0 (AS5600 wrap) while TIM3 passes 65535 -> 0
    float worst = run_motion(4000.0f, 300.0f, 3000, 1, &slips, &ok);
    CHECK(worst < 6.0f, "worst error %f counts", worst);
    CHECK(slips == 0, "%u slips on a clean encoder", (unsigned)slips);
    CHECK(ok, "fault on a clean run");
    worst = run_motion(100.0f, -450.0f, 3000, 1, &slips, &ok);
    CHECK(worst < 6.0f, "worst error %f counts (backwards)", worst);
    CHECK(slips == 0, "%u slips backwards", (unsigned)slips);
}

static void test_wrong_quad_direction_is_caught(void){
    uint32_t slips; bool ok;
    float worst = run_motion(1000.0f, 300.0f, 3000, -1, &slips, &ok);
    CHECK(slips > 0, "a reversed encoder was never re-anchored");
    CHECK(worst < 2.0f * STEER_FILTER_SLIP_COUNTS, "worst error %f with a reversed encoder", worst);
}

static void test_many_passes_per_ms_equal_one(void){
    SteerFilter a, b;
    steer_filter_init(&a, &NOISE);
    steer_filter_init(&b, &NOISE);
    steer_filter_step(&a, 0, 1000); steer_filter_step(&b, 0, 1000);
    steer_filter_mag(&a, 2000, 0); steer_filter_mag(&b, 2000, 0);
    for (uint32_t t = 1; t <= 50; t++){
        steer_filter_step(&a, t, 1010);
        for (int i = 0; i < 100; i++) steer_filter_step(&b, t, 1010);
    }
    CHECK(fabsf(a.theta - b.theta) < 1e-4f && fabsf(a.p11 - b.p11) < 1e-4f,
          "repeated passes in one ms changed the result: %f vs %f", a.theta, b.theta);
}

static void test_magnet_loss_restarts(void){
    SteerFilter f;
    steer_filter_init(&f, &NOISE);
    steer_filter_step(&f, 0, 0);
    steer_filter_mag(&f, 500, 1);
    uint32_t t = 1;
    for (; t < 1 + STEER_FILTER_MAG_TIMEOUT_MS + 5; t++) steer_filter_step(&f, t, 0);
    CHECK(!steer_filter_valid(&f, t), "valid without the magnet for %u ms", (unsigned)t);
    CHECK(!f.started, "not restarted after a magnet loss");
    steer_filter_mag(&f, 700, t);
    CHECK(steer_filter_valid(&f, t) && fabsf(f.theta - 700.0f) < 1e-3f, "not re-seeded: %f", f.theta);
}

static void test_bad_gyro_is_ignored(void){
    SteerFilter f;
    steer_filter_init(&f, &NOISE);
    steer_filter_step(&f, 0, 0);
    steer_filter_mag(&f, 123, 0);
    steer_filter_gyro(&f, NAN);
    steer_filter_gyro(&f, INFINITY);
    CHECK(isfinite(f.theta) && isfinite(f.omega) && f.started, "a non-finite gyro broke the filter");
}

static void test_stationary_noise_is_smoothed(void){
    SteerFilter f;
    steer_filter_init(&f, &NOISE);
    srand(7);
    float worst = 0.0f;
    for (uint32_t t = 0; t < 5000; t++){
        steer_filter_step(&f, t, 777);
        if (t % 10 == 0){
            int n = (rand() % 5) - 2;  // +-2 counts, much more than the measured 1.4 std
            steer_filter_mag(&f, (uint16_t)(3589 + n), t);
            steer_filter_gyro(&f, 0.0f);
        }
        if (t > 100){
            float e = fabsf(wrap_diff(f.theta, 3589.0f));
            if (e > worst) worst = e;
        }
    }
    CHECK(worst <= 2.0f, "stationary error %f counts", worst);
    CHECK(f.slips == 0, "slip while stationary");
}

int main(void){
    test_starts_from_first_magnet_reading();
    test_zero_variance_is_floored();
    test_tracks_motion_through_both_wraps();
    test_wrong_quad_direction_is_caught();
    test_many_passes_per_ms_equal_one();
    test_magnet_loss_restarts();
    test_bad_gyro_is_ignored();
    test_stationary_noise_is_smoothed();
    printf(failures ? "%d FAILED\n" : "all passed\n", failures);
    return failures != 0;
}
