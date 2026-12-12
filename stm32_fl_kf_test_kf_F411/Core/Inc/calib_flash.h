/**
  * @file    calib_flash.h
  * @brief   Flash persistence for the boot-time calibration record
  *          (zero reference + optional harmonics coefficients) - see
  *          cal_poll()/ekf_zero_calibrate()/cal_harmonics_sweep_stop()
  *          in mobility_peripherals.c for how/when this is read and
  *          written, and track.md for the full design.
  */
#ifndef __CALIB_FLASH_H
#define __CALIB_FLASH_H

#include <stdint.h>
#include <stdbool.h>
#include "mobility_peripherals.h"  // CAL_NUM_COEFFS, CAL_HARMONIC_ORDER

/* Persists the zero reference + orientation + (optionally) on-chip-
 * fitted harmonics coefficients across power cycles, so a boot that
 * finds a valid record here can skip straight to a warm start
 * (cal_poll()'s CAL_DONE_FROM_FLASH path) - read the AS5600's own live
 * absolute reading right now and derive theta from it directly - see
 * track.md's "why no periodic position snapshot is needed" writeup
 * (the AS5600 is absolute; once the zero reference is known, reading
 * it right now at boot IS the wheel's current position, no motion or
 * stored "last position" needed).
 *
 * CHANGED (autocal_kf_test_F411_now, 2026-12-09): written as soon as a
 * manual ZERO_CAL is received (ekf_zero_calibrate()), not only after a
 * harmonics fit completes - harmonics_valid distinguishes "zero known,
 * harmonics not yet fit" (coeffs all 0.0f, harmonics_valid=0) from
 * "both known" (harmonics_valid=1) - see ekf_zero_calibrate()/
 * cal_harmonics_sweep_stop() in mobility_peripherals.c.
 *
 * CHANGED (2026-12-10): the `orientation` field added 2026-12-09 is
 * REMOVED again (version 2 -> 3) - the limit switches are now a fixed,
 * symmetric +-135 degrees from zero for every wheel, so there is
 * nothing per-mounting left to persist - see the limit-switch comment
 * in mobility_peripherals.h (above CAL_BOOT_DELAY_MS).
 *
 * CHANGED (2026-12-10, later): also persists the 5 runtime-tunable EKF
 * Q/R values (version 3 -> 4) - the user explicitly asked that tuned
 * KF parameters, not just the zero reference, survive a reset/power
 * cycle. These 5 floats are ALWAYS meaningful once any record is valid
 * (unlike harmonics, there is no real "not yet tuned" state - they
 * hold either the compile-time *_DEFAULT or the last tuned value,
 * never garbage) - see ekf_tune()/cal_save_flash_record() in
 * mobility_peripherals.c. ekf_tune() itself does NOT write flash on
 * every single call (see CAL_TUNE_FLASH_DEBOUNCE_MS in
 * mobility_peripherals.h) - only ZERO_CAL and a completed harmonics
 * sweep still write immediately, same as before.
 *
 * Lives at a FIXED address in flash SECTOR 7 (the last 128KB sector of
 * this F411CEUx's 512KB flash) - chosen because the compiled firmware
 * itself (currently ~44KB) sits entirely within sector 0, nowhere near
 * here, so NO linker script change is needed to reserve this.
 *
 * Explicitly NOT wear-leveled: this is only ever written once per
 * explicit calibration event (a ZERO_CAL, a completed harmonics sweep,
 * or a DEBOUNCED batch of TUNE_EKF changes - see above), never on
 * every boot once a valid record exists and never once per individual
 * CAN frame - do not "improve" this into a periodic auto-write or a
 * per-frame write, flash sectors have a finite (~10k cycle) erase/
 * program endurance. */
#define CALIB_FLASH_ADDR    0x08060000u   // FLASH_SECTOR_7
#define CALIB_FLASH_MAGIC   0x4B43414Cu   // "KCAL"
#define CALIB_FLASH_VERSION 4u            // bumped (autocal_kf_test_F411_now, 2026-12-10, later) - added
                                           // the 5 EKF Q/R tuning fields, see above

typedef struct {
    uint32_t magic;              // CALIB_FLASH_MAGIC, or anything else (incl. erased 0xFFFFFFFF) = not valid
    uint32_t version;            // CALIB_FLASH_VERSION - bump on any layout change
    uint32_t harmonic_order;     // CAL_HARMONIC_ORDER at write time - sanity-checked on load
    uint32_t mag_zero_offset;    // ekf_mag_zero_offset at write time, raw AS5600 units, ALREADY
                                  // harmonics-bias-corrected if cal_live_coeffs_valid was true at
                                  // write time (see ekf_zero_calibrate()'s own comment)
    int32_t  quad_zero_offset;   // ekf_quad_zero_offset at write time, raw TIM3 units - NOTE: cal_poll()'s
                                  // boot-time warm start loads this but then IMMEDIATELY recomputes it
                                  // fresh, never trusts it verbatim - TIM3's counter resets to 0 every
                                  // power cycle, so a PREVIOUS boot's quad_zero_offset is physically
                                  // meaningless once that happens (only mag_zero_offset survives as-is,
                                  // since the AS5600 is absolute).
    uint32_t harmonics_valid;    // 0 if coeffs below are still the all-0.0f neutral default (no sweep
                                  // completed yet), 1 if a harmonics sweep has actually been fit
    float    coeffs[CAL_NUM_COEFFS]; // a0,a1,b1,a2,b2 - raw AS5600-count units (NOT degrees - see
                                      // cal_poll()'s own comment on this unit-conversion distinction) -
                                      // all 0.0f (a true no-op correction) until harmonics_valid=1
    float    fit_rmse;           // self-check, raw-count units - see CAN_Send_CalibStatus(). 0 until
                                  // harmonics_valid=1
    float    domain_coverage;    // self-check, raw-count units - see CAL_MIN_COVERAGE_COUNTS. 0 until
                                  // harmonics_valid=1
    // NEW (2026-12-10, later): the 5 runtime-tunable EKF Q/R values at write time - see
    // ekf_tune()/cal_save_flash_record() in mobility_peripherals.c. Always meaningful (either
    // the compile-time *_DEFAULT or the last tuned value) - no validity flag needed, unlike
    // harmonics_valid above.
    float    ekf_q_theta;
    float    ekf_q_omega;
    float    ekf_r_mag;
    float    ekf_r_gyro;
    float    ekf_r_quad;
    uint32_t crc32;               // over every field above, computed LAST - catches a torn/partial write
} CalibFlashRecord;  // 18 words = 72 bytes, every field naturally 4-byte aligned

bool calib_flash_load(CalibFlashRecord *out);        // false if magic/version/order/crc32 don't all check out
bool calib_flash_save(const CalibFlashRecord *rec);  // true on success (verified by reading it back)

#endif /* __CALIB_FLASH_H */
