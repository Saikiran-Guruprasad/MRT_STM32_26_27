# Calibration issues — `autocal_kf_test_F411_now` (zip_to_check.zip)

## Context
After a ZERO_CAL (works), a reset warm-starts from flash and CAL_HOMING drives the steering wheel back toward zero in the **correct direction**, but it stops at the wrong physical angle, and the live plot looks as if its zero has shifted. Below is the analysis of how the current code causes this, followed by the fixes to apply.

## Root cause (most likely): TIM3's 16-bit wrap does not match 16128 ticks per revolution
- `ekf_update_quad()` (mobility_peripherals.c:745) computes `ticks = raw_tim3 - ekf_quad_zero_offset`, then `wrap(ticks * 4096/16128)`.
- TIM3 is a 16-bit counter (`Period = 65535`, main.c:547), and 65536 is **not** a multiple of 16128: 65536 mod 16128 = 1024 ticks, which is **260 AS5600 counts, about 22.9°**.
- After a reset TIM3 = 0, and the warm start (`cal_poll()` → `cal_quad_zero_for_theta()`, :986/:1133) anchors quad at that point. If the homing motion makes TIM3 count **down**, it immediately wraps 0 → 65535, and the quad angle jumps by about 22.9°.
- Quad is fused on **every main-loop iteration** (thousands per second, R_quad = 0.1 rad²). Mag is fused only once per I2C round (R_mag = 0.05 rad²). Quad therefore dominates, and `ekf_theta` follows the wrong quad value.
- CAL_HOMING (:1179) then stops when `ekf_theta ≈ 0`, which leaves the wheel physically about 20° off. The motor does turn the right way at first, which matches what you saw.
- **Tell-tale sign:** this depends on which side of zero the wheel starts. Homing from one side works; from the other side it lands about 23° off. The same wrap can also hit during normal running or during ZERO_CAL whenever TIM3 crosses 0 ↔ 65535.
- The harmonics sweep (`ticks_rel`, :1163) has the same wrap problem, so its "ground truth" can jump by 260 counts partway through a sweep.

## Other errors found in the calibration code
1. **Harmonics a0 term is applied as a real bias (big zero shift).** The sweep's reference angle is TIM3 at the moment of START (arbitrary), so the fitted `a0` comes out as roughly the raw AS5600 reading at sweep start. That can be anywhere up to ±2048 counts. `cal_current_bias()` subtracts it from every mag reading. If ZERO_CAL was done **before** the sweep (the documented order), the stored `mag_zero_offset` has no a0 in it, so mag-derived theta moves by a0 as soon as STOP is sent, and again after every reset. The comment at :1245 says this effect is "typically small"; it is not.
2. **Homing fights the CMD_TTL watchdog.** main.c:217 calls `motors_stop()` every loop once 200 ms pass without a PWM frame. With no rpi sending frames, homing PWM is wiped right after `cal_poll()` sets it, so there is almost no drive. With teleop running, each idle (pwm = 0) EXPLICIT_PWM frame also overwrites the homing PWM.
3. **Homing taper stalls before reaching tolerance.** PWM = 40·|err|/15° gives only about 13/255 at 5° of error. A geared DC motor will not move at that duty, so the wheel stalls several degrees short. It then times out (CAL_HOMING_FAILED) and is left off-zero.
4. **Flash erase freezes the MCU for about 1–2 s.** Erasing sector 7 (128 KB) stalls flash fetches, including ISRs. The limit-switch EXTI cannot respond during that time, and the EKF loses that time (dt is clamped to 0.05 s). The TUNE_EKF debounced write (`cal_poll()`, :1096) can run while the motor is moving.

## Plot-side causes of the "shifted zero"
- `live_wheel_plot.py:259-262` derives `_mag_zero_ref` and `_quad_zero_ref` **once**, from the first sample, as `raw - fused_theta`:
  - If the dashboard keeps running across an STM reset, `_quad_zero_ref` goes stale because TIM3 restarts at 0. The raw_quad trace is then shifted by an arbitrary amount.
  - If the dashboard starts after a reset, the first sample comes while the wheel is homing (2 Hz raw_mag against 100 Hz fused), and it is taken from a fused theta that is already wrong because of the quad bug. raw_mag and fused theta then agree with each other but are both shifted.
- `wheel_teleop_node.py:365-368` computes `raw_quad % 16128` on a 0..65535 count. The plotted raw_quad jumps about 22.9° whenever TIM3 crosses 0/65535 (same root cause as the firmware bug).
- If `mag_bias_harmonics_path` is set, `fused_theta_deg_corrected` (:319) applies a second, rpi-side harmonics correction to an already-zeroed theta. The constant term shifts the plotted zero again, and the mag reference uses the *raw* fused value while the plotted line uses the *corrected* one.

## Fixes (recommended)
1. **TIM3 period = 16127** (in the .ioc and in `MX_TIM3_Init`, main.c:547), so the hardware counter wraps exactly once per wheel revolution. `ekf_update_quad`, `cal_quad_zero_for_theta`, `ekf_zero_calibrate` and the harmonics sweep then become wrap-consistent with no code change, because their int32 differences are already reduced by `ekf_wrap`. The `enc1_count` telemetry becomes 0..16127, so the rpi's `+65536` sign fix becomes harmless and the `% 16128` math becomes correct.
2. **Drop a0 from the applied bias**: evaluate `cal_eval_bias_with_coeffs()` with `coeffs[0]` treated as 0 (still fit it, then discard it). Re-send ZERO_CAL once after reflashing so the stored `mag_zero_offset` is consistent.
3. **Homing**:
   - In main.c, skip the CMD_TTL `motors_stop()` while `cal_state == CAL_HOMING`.
   - In `CAN_ProcessRx` (exp_pwm_msg), ignore pwm = 0 frames during homing; a nonzero frame aborts homing (operator override).
   - Add `CAL_HOMING_MIN_PWM` (a PWM floor, tuned on the rig) so the taper never drops below stiction.
4. **Flash write**: only flush the debounced TUNE_EKF save while both motors' compare registers are 0 / no PWM command is active.
5. **live_wheel_plot.py**:
   - Reset `_mag_zero_ref` and `_quad_zero_ref` to `None` after a fused-data gap of more than 1 s (STM reset).
   - Only lazy-derive them when `|fused_omega|` is small, so the derivation happens while the wheel is stationary.
   - Make sure `mag_bias_harmonics_path` is unset when on-chip harmonics are in use.

Critical files: `Core/Src/main.c`, `Blackpill_Wheel_Node_FL.ioc`, `Core/Src/mobility_peripherals.c` (`cal_eval_bias_with_coeffs`, `cal_poll` homing, `CAN_ProcessRx`), `live_wheel_plot.py`. The edits go into the extracted project wherever you want it to live; the zip itself is untouched.

## Verification
1. Flash. With the wheel at the front mark, send ZERO_CAL.
2. Jog to about +60°, reset, and confirm it homes onto the mark. Repeat from about −60°. Both must land within ±2°; before the fix, one side lands about 23° off.
3. With no rpi running, reset away from zero. Homing must still complete (CMD_TTL fix).
4. Jog across the TIM3-wrap side for a few seconds. raw_quad and fused theta must have no 22.9° steps.
5. Run a harmonics sweep, then STOP. Fused theta at the front mark must stay at about 0 (a0 fix).
6. Keep the plot running across an STM reset. All three traces should re-align at about 0 once homing completes.
