# Wheel node firmware: context handoff (state 2026-12-10)

Read this first. It is dense on purpose. Paths are relative to `Desktop/STM32` unless stated.

## 1. What and where
- **The final code** is the 4 projects `Blackpill_Wheel_Node_{1,FL,BR,BL}_F401`. Note that `_1_` is FR.
  - **2026-12-19: all 8 wheel projects (F401 and F411; FR, FL, BR, BL) run the simplified code** first written for `Blackpill_Wheel_Node_1_F401`. No Kalman filter on the board (`steer_filter.*` and `steer_filter_host_test.c` are empty), `mobility_peripherals.*` holds only what `main.c` uses. **Sections below that describe the filter, the type 4 / type 10 frames or the UART debug line are history.** Protocol 3 of the rover_2027 branches `wheel-sensors/*` (not merged to main): type 12 steering in TXB0, type 13 drive in TXB1, every 10 ms, command timeout 200 ms, TXB2 = events. Hashes FR 0x7623, FL 0xda58, BR 0x091b, BL 0x49e1. Current (data1 of types 12 and 13) is raw since 2026-12-19: `adc >> 4`, uint8 0..255, no calculation; ROS still decodes it as int8 x 0.1 / 0.25 A with -128 = NaN, so its amps are meaningless until ROS changes. Intended differences between projects: `board_config.h`; `PWR_REGULATOR_VOLTAGE_SCALE1` on F411; TIM5 prescaler 14 on FL/BL F401 (575 elsewhere); BL F401's `dbg_trap.*` and `stm32f4xx_it.c` hooks were moved out on 2026-12-19 to `wheel_flash/bl_dbg_trap_backup/` (never in git), so BL's `Core/` matches the others. Later on 2026-12-19 (user): sensor frames stay at 10 ms (50 Hz was tried and reverted the same day), and the ~2.4 s of boot delays and PC13 blinks are back in all 8. The PWM prescaler difference is deliberate (user, 2026-12-19): do not unify it. Checked against `wheel-sensors/ros-and-firmware` 8307fff0: hashes, ids, frames and timings match; that commit adds a ROS->board `steer_end` frame (type 10, 130 degree stop) which these boards ignore. ROS `configs/mobility/calibration.yaml` there still has the old zeros (FR 1724, FL 319, BR 3589, BL 3292; 2026-12-13 values are 811, 3466, 2148, 989), and ROS applies them even while `unverified`. Old code: git stashes "All wheel nodes before copying the simplified FR code 2026-12-19" and, for FR F401, "Wheel_Node_1_F401 uncommitted edits before clean reset 2026-12-19". Built, not bench-tested.
  - Their `Core/` trees are byte-identical except `Core/Inc/board_config.h`. Since 2026-12-12 all four carry the CAN dropout fix and the I2C changes (§11b).
  - Edit one project, then `cp` the shared files to the other 3, then check with `diff -rq` on `Core/`.
  - They are untracked in the STM32 git repo. Nothing has been committed. Commit only when asked, gitmoji style, no AI trailers.
- **Boards:**

  | board | NODE_ID | STEER_ZERO (rad) | R_MAG | R_GYRO |
  |---|---|---|---|---|
  | FR | 1 | 1.244058 | 1.45 | 1.16 |
  | FL | 2 | -0.966408 | 0.55 | 1.37 |
  | BR | 3 | -2.988195 | 0.05 | 2.72 |
  | BL | 4 | 1.517107 | 0.84 | 1.23 |

  - Recalibrated 2026-12-13 (zero, R_MAG, R_GYRO only; mag_zero_offset FR 811, FL 3466, BR 2148, BL 989 AS5600 counts, STEER_ZERO = wrap_pi(counts * 2 pi / 4096)). Same values in every F401 and F411 project and in rover_2027 `configs/boards/<wheel>.yaml` (local clone, branch `config`).

  - All four share: Q_THETA 424.97, Q_OMEGA 4249.72, R_QUAD 1.0.
- **Hardware and project settings:** **STM32F401CCU6** on all four boards (confirmed by the user). The projects were switched from CEU6: linker `STM32F401CCUX_*.ld` (64K RAM / 256K flash, `_estack` 0x20010000); `.cproject` MCU STM32F401CCUx and define `STM32F401xC`; `.ioc` CPN STM32F401CCU6 / Name STM32F401C(B-C)Ux; `.mxproject`; `board_config.h` `CHIP_STM32F401CCU`. `stm32f401xc.h` was added from `~/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.3` (the same CMSIS version as the project). The startup file stays `startup_stm32f401ceux.s` (same vector table). The CPU runs at 72 MHz from the internal oscillator. CubeIDE managed build, MCP2515 over SPI2 (prescaler /16, crystal 8 MHz), CAN at 500 kbit/s.
- **Sources, each authoritative for its own part only:**
  - **ROS2 repo** `Desktop/rover_2027` (branch `config`, uncommitted): the CAN contract, in `configs/can/classes/wheel.yaml`.
  - **F411 wheel projects** (`Blackpill_Wheel_Node_1` = FR, `_FL`, `_BR`, `_BL`): since 2026-12-13 they carry the F401 code. `Core/` was copied from the matching `_F401` project; only these stay F411-specific: the startup file and linker scripts, the CMSIS headers, `board_config.h` `CHIP_STM32F411CEU`, and `main.c` `PWR_REGULATOR_VOLTAGE_SCALE1`. Each `.ioc` got `I2C1.ClockSpeed=50000` and SPI2 /16. Same pins and 72 MHz clock as the F401. All four build with 0 warnings and 0 errors (after CubeIDE regenerates the Debug makefiles to add `steer_filter.c`). Copy F401 changes over in the same way. The old F411 EKF/ZERO_CAL/TUNE_EKF/accel code is gone.
  - **`Downloads/its_done_bro.zip`:** the KF and calibration only. It is a test rig; its hardware setup is not used.
  - **`Downloads/wheel_calib_{FR,FL,BR}.txt`** plus **`wheel_value_notes.md`:** the per-wheel values.
  - **`Downloads/Blackpill_firmware_review.pdf`:** the review. The user said its open fixes are **NOT wanted**.
- **User rules:**
  - The base code works. Build over it, never rewrite it.
  - Prefer changing ROS over changing hardware.
  - Mention large ROS changes before making them.

## 2. Files (Core/)
| File | Role |
|---|---|
| `Src/main.c` | CubeMX init plus boot sequence and main loop (USER CODE regions only) |
| `Inc/main.h` | EFP: `motors_hard_off()` (TIM5 CCR3 and CCR4 = 0), `iwdg_start()` (PR=4 /64, RLR 249, about 0.5 s, frozen in debug), `iwdg_feed()` |
| `Src/mobility_peripherals.c/.h` | Whole app layer: I2C sensor sequencer, CAN frames, motors, limit switches, UART debug, steer glue |
| `Src/steer_filter.c`, `Inc/steer_filter.h` | Kalman filter (struct + functions), ported from the zip |
| `Src/CANSPI.c/.h`, `Src/MCP2515.c/.h` | MCP2515 driver: filters, TX mailboxes, event queue, RX |
| `Src/stm32f4xx_it.c` | Fault handlers call `motors_hard_off()` first |
| `Inc/board_config.h` | Per board. Normally generated by ROS `rover_configs write_board_header`; now a hand placeholder (`BOARD_PLACEHOLDER 1`, `CONFIG_HASH 0`) |
| `steer_filter_host_test.c` (project root) | Host test, 8 cases |

## 3. Pins and peripherals
- **TIM5 PWM** (488 Hz, ARR 255):
  - PWM1 = CH3 (PA2), PWM2 = CH4 (PA3). DIR pins on every wheel: drive DIR1 (PA4), steering DIR2 (PA5).
  - Right wheels (FR node 1, BR node 3): drive CH4, steering CH3.
  - Left wheels (FL node 2, BL node 4), since 2026-12-14: drive CH3 (PWM1 + DIR1), steering CH4 (PWM2 + DIR2). The user asked for this to undo an earlier wiring change on the left side.
  - Chosen by `DRIVE_PWM_CH` / `STEER_PWM_CH` in `mobility_peripherals.h` from NODE_ID, so the code stays identical on all 8 projects.
- **Encoders:**
  - Drive encoder on TIM3 (PA6/PA7), 10562.2 counts per wheel turn (28 × 377.22).
  - Steering quad on TIM2 (PA0/PA1), 16128 counts per steering turn (28 × 19.2 × 30), handled as a 16-bit counter.
  - Picked by `DRIVE_QUAD_TIM` / `STEER_QUAD_TIM` in `mobility_peripherals.h`. They were the other way round (drive TIM2, steering TIM3) until 2026-12-13, when the rover showed them swapped (seen on the right wheels); changed on all 8 wheel projects.
- **ADC1** with circular DMA: `adc_buf[0]` = PB0 steering current, `adc_buf[1]` = PB1 drive current. Since 2026-12-13 the firmware does no current calculation: SENSORS data0-1 / data2-3 carry `adc_buf[1]` / `adc_buf[0]` as raw 12-bit ADC counts (0..4095, never invalid). `current_e2_amp` and the `*_CURRENT_OFFSET` / `*_CURRENT_SCALE` macros are gone from all 8 wheel projects; any conversion to amps belongs in ROS. A regenerated `board_config.h` may bring the macros back; they are unused.
- **I2C1** with DMA: AS5600 (0x36) angle register 0x0E and status 0x0B (bit 5 = MD, magnet detected); BNO055 (0x28) gyro 0x14 and SYS_STATUS 0x39.
  - The read sequence runs every 10 ms, one DMA step per `i2c_poll()` call.
  - A step that takes more than 20 ms triggers `i2c_bus_recover()`, which bit-bangs 9 clocks plus a STOP and then re-inits. A failed re-init counts `i2c_err_count`; it does not call Error_Handler.
  - The BNO055 is retried every 1 s while it is down.
- **Limit switches** (EXTI rising edge, pull-down, high = pressed, `DEBOUNCE_TIME` 20 ms): PB2 is left (blocks dir 0), PB10 is right (blocks dir 1).
- **LEDs and outputs:**
  - PC13 (CAN_DEBUG): heartbeat LED. Each heartbeat reply queued lights it 200 ms, then at least 200 ms dark (`heartbeat_led_pulse` / `heartbeat_led_poll`, 2026-12-11); with ROS's 100 ms heartbeat it blinks steadily, with no heartbeat it stays dark. Lit on LOW (Blackpill on-board LED): `HEARTBEAT_LED_ON` flips it.
  - PC14 (SPI_debug): on when the MCP2515 is OK.
  - PC15 (I2C_debug): on when `i2c_sensors_ok()`, i.e. `bno_ok && as_ok`. MD is not checked (user's call, 2026-12-11; to be improved later).
  - PA8: set high at boot; its purpose is unknown.
- **USART1** (PA9, 115200): a debug line at 10 Hz: `IMU ... | AS ... | KF ok th slip | i2c_err`.
- **TIM1** at 1 MHz drives `delay_us`.

## 4. CAN contract (ID = NODE_ID<<5 | type, little-endian)
- **RX motors**, type 9, DLC must be exactly 5: `int16 drive`, `int16 steer` (duty × 0.001, ±1000), `uint8 seq`.
  - Out-of-range frames are dropped.
  - `seq` 0 = safe frame (both motors 0).
  - The frame refreshes `last_motors_tick` and clears `motors_timed_out`.
- **RX heartbeat**, type 2, DLC ≥ 2. It triggers the **TX heartbeat_reply**, type 6, DLC 8:
  - bytes 0-1: uint16 sum of the request bytes;
  - byte 2: state bits — 0 restarted (until 1 s after the first reply), 1 limit_left, 2 limit_right, 4 filter_fault, 5 motors_timed_out;
  - byte 3: PROTOCOL_VERSION 1;
  - bytes 4-5: CONFIG_HASH;
  - byte 6: last_seq;
  - byte 7: overflows, always 0.
  - Bit 3, steer_cut, is always 0 since 2026-12-17 (the software steering limit was removed).
- **TX sensors**, type 4, DLC 8, sent every 20 ms through the TXB0 mailbox (a pending frame is replaced). Four int16 fields, -32768 = invalid:
  - drive current, 0.01 A;
  - steer current, 0.01 A;
  - drive velocity, 0.001 rad/s;
  - steer angle, 0.0001 rad.
- **TX limit**, type 10, DLC 2: left, right (1 = pressed). Sent when the state changes.
- **Sensor check**, type 3: the request and the reply use the same ID. The reply is 4 bytes: AS status, BNO status, bno_ok, i2c_err. This is legacy; ROS doesn't use it.
- **MCP2515 hardware filters:** motors and heartbeat go to RXB0, sensor_check to RXB1.
- **Event frames** (replies, limit, check) use a 4-deep queue and go out through TXB1 or TXB2, whichever is free. A frame not ACKed within 100 ms is dropped. Priority TXB1 = TXB2 > TXB0.
- **How ROS reads it:**
  - A reply shorter than 8 bytes, or a hash mismatch, makes the board "not ready". When a board is not ready, `wheel_track.py` ignores its steer_angle and velocity.
  - The placeholder hash 0 is reported as "flashed with another configuration". A real `board_config.h` must be generated from ROS once no value is `to_be_confirmed`.

## 5. Boot (main.c)
1. HAL and clock init, CubeMX MX_* init.
2. ADC DMA start; release IMU_RST; recover the I2C bus if it is busy; start TIM1.
3. DIR pins low, compares 0, **then** PWM start.
4. Start the encoders. Blink, delay, PA8 high.
5. Delay 1 s, `CAN_ConfigFilters()`, `CANSPI_Initialize()`, delay 1 s.
6. `imu_boot_init(1000)`, `uart_dbg_boot`.
7. Set the ticks, `i2c_seq_sync()`, `steer_init()`, `CAN_FlushRx()`. Old frames are dropped, so the motors stay at 0 until the first fresh frame.
8. Record `iwdg_reset_seen`, clear the reset flags (RMVF), `iwdg_start()` (last, because boot takes about 2.5 s).

## 6. Main loop, each pass (about 100 µs delay at the end)
1. `iwdg_feed()` (the only feed).
2. `i2c_poll()` (sensor reads; feeds the filter's mag and gyro updates), `steer_poll()`, `uart_dbg_poll()`.
3. Every 200 ms: if CAN is not OK or is bus-off, `motors_stop()`, re-init, then flush RX.
4. If 1000 ms (`COMMAND_TIMEOUT_MS`, 200 until 2026-12-17) has passed since the last motors frame: `motors_stop()` and `motors_timed_out = true`. One timer covers both motors (contract).
5. Every 20 ms: `CAN_Send_Sensors()`.
6. `limit_poll()`, update the LEDs.
7. `CAN_ProcessRx()`:
   - drains up to 8 frames;
   - heartbeat and check frames are handled in arrival order;
   - only the newest valid motors frame is applied, once, through `motors_apply()`.
8. `CANSPI_TxService()`.

## 7. Motors and limit switches
- **`motors_apply`:**
  - duty → compare: `(|v|*255+500)/1000`;
  - sign → DIR: dir = v > 0, XOR `INVERT_*_MOTOR`;
  - drive goes to CH4, steering to CH3.
- **`motor_set` (interrupts off):**
  - Steering (CH3) sets `cmd_dir_exp` and the PA5 level; its compare is forced to 0 if `dir_blocked(dir)`.
  - Drive (CH4) is never blocked.
- **EXTI callback:** on a debounced press, zero CH3 if the steering is moving into that switch. Moving away is allowed.
- **Software steering limit: removed 2026-12-17** at the user's request (was ±130°, `STEER_SOFT_LIMIT_DEG` / `steer_soft_limit_poll()`), in all 8 wheel projects. Only the limit switches stop the steering in firmware now; ROS limits it to ±90° (`configs/mobility/limits.yaml` `steer_limit`).
- **Command timeout: 1000 ms since 2026-12-17** (user; was 200). It is in `board_config.h`, which ROS generates from `frames.motors.timeout` in `wheel.yaml`: ROS was not changed, so a regenerated header would bring the old value back.
- **`motors_stop`:** both compares 0; the DIR pins are kept.
- **Faults:** `Error_Handler` and the fault handlers call `motors_hard_off()`; then the IWDG resets the board.

## 8. Steering KF (`steer_filter.c`, from the zip)
- **State:** theta (AS5600 counts, 0..4096, wrapped) and omega (counts/s), plus covariance p11, p12, p22.
- **Predict, at most once per ms in `steer_filter_step(now, STEER_QUAD_TIM)`:**
  - F = [[1, dt], [0, 1 − dt/0.15]], Q = (q_theta, q_omega) × dt.
  - If dt > 50 ms, it counts as a stall, not elapsed time.
  - The quad update follows in the same step (once per ms, never every pass).
- **Mag update** (`steer_filter_mag`, on every successful AS5600 read; the MD gate was removed 2026-12-11 at the user's request, to be improved later):
  - H = [1, 0], R = r_mag.
  - The first reading seeds theta and anchors the quad offset.
  - If |quad − mag| > 114 counts, the quad is re-anchored, `slips` is counted, and a fault is held for 1 s.
- **Gyro update** (`steer_filter_gyro`, only when BNO status = 5): H = [0, 1], R = r_gyro. Input: `gx × 0.0625 deg/s × 4096/360`.
- **Quad update:** the steering quad count is unwrapped through an int16 delta, scaled by 4096/16128, H = [1, 0], R = r_quad.
  - If the count hasn't changed for 3 s, the quad is not fused.
- **Restarts:** if there is no mag reading for more than 200 ms, the filter restarts and is invalid until the next mag reading. Non-finite values also restart it. An R ≤ 0 is floored to 1.
- **Output, in `steer_angle_e4_rad()`:**
  - invalid if the filter is not valid;
  - otherwise rad = theta × 2π/4096, negated if `INVERT_STEER_SENSOR`, then `wrap_pi(a − STEER_ZERO)`, × 10000.
- **Fault bit:** `steer_filter_fault` = not valid, or a slip within the last 1 s → state bit 4.

## 9. ROS-side changes made (rover_2027, uncommitted)
- **`configs/boards/{fl,fr,br}.yaml`:** `steer_zero` plus a `steer_filter:` block (`q_theta`, `q_omega`, `r_mag`, `r_gyro`, `r_quad`).
  - `bl.yaml`: `steer_zero`, `r_mag` and `r_gyro` are `to_be_confirmed`.
- **Config loading:**
  - `rover_configs/wheel_boards/config_loader.py` CALIBRATION gains `steer_filter_*`;
  - `board_config.py` BoardConfig gains 5 float fields;
  - the header writer emits `STEER_FILTER_*`.
- **Gear ratio:**
  - `wheel.yaml` `gear_ratio_key` → `rover_description/.../rover_motors.yaml` `encoders.drive_gear_ratio: 377.22` (new key);
  - the simulator's `drive_motor.gear_ratio` 50 is untouched.
- **Chip and crystal:** `configs/can/nodes.yaml` sets `chip: stm32f401ccu` and `crystal_hz: 8000000` for fr, fl, br and bl (fr was stm32f411ceu). The tests now use wrist's chip and `invert.drive_motor` as their unconfirmed examples.
- **Docs:** `docs/can/README.md` and `docs/hardware/README.md` now say the bus runs at 500 kbit/s and the wheel crystal is 8 MHz.
- **Tests:** `src/tests/unit/config/` gives 186 passed, 2 skipped (ruff clean). `test_wheel_boards.py` and `test_rover_configs.py` were updated. The READMEs were updated.

## 10. Build and test recipes
- **ARM build:**
  - The projects' own `Debug/` makefiles are stale CubeIDE output. They still say `STM32F401xE` / `CEUX` and don't list `steer_filter.c`; CubeIDE regenerates them from `.cproject` on its next build. For a command-line build:
  1. Copy the project to a temp folder (last used: `%LOCALAPPDATA%\Temp\wheel_ccu6_build`).
  2. In the copy's `Debug/` makefiles, `sed` `STM32F401xE`→`STM32F401xC` and `STM32F401CEUX`→`STM32F401CCUX`.
  3. Add `steer_filter.c/.o/.d` to `Core/Src/subdir.mk`, and `steer_filter.o` to `objects.list`, next to `stm32f4xx_it`.
  4. Put the toolchain on PATH: `STM32CubeIDE_1.17.0/STM32CubeIDE/plugins/*gnu-tools-for-stm32.12.3*/tools/bin` and `*make*/tools/bin`.
  5. In `Debug/`, run `make -j8 all`.
  - Last result (CCU6, with the soft limit): 0 warnings and 0 errors on all four; text 43.7 KB, data plus bss 3.5 KB.
- **Host test** (msys64 gcc, from the project root):
  `gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc steer_filter_host_test.c Core/Src/steer_filter.c -lm`
  - Result: all passed.
- **Python:** `C:\Users\Saikiran Guruprasad\AppData\Local\Programs\Python\Python312\python.exe`. The `python` command is a WindowsApps stub, so use this path.
- The source files use CRLF line endings (e.g. `main.h`). Keep them CRLF when editing with scripts.

## 11. Open items
- **BL calibrated 2026-12-11** from `wheel_calib_BL.txt` (arrived via WhatsApp: `AppData/Local/Packages/5319275A.WhatsAppDesktop_*/LocalState/sessions/*/transfers/2026-50/`). Zero 3292 counts, R_MAG 12.56, R_GYRO 0.96. Only R_MAG and R_GYRO are taken from the file; Q and R_QUAD stay as the previous BL code had them (user, 2026-12-11: the file's 0 Q / R_QUAD are intentional).
- **Q/R_QUAD mismatch:** firmware `board_config.h` has Q_THETA 424.97, Q_OMEGA 4249.72, R_QUAD 1.0; the ROS board YAMLs have 1.0, 50, 0.5. Resolve before generating headers from ROS.
- **wheel_flash/** (2026-12-11): hex files of all four projects, built in `%LOCALAPPDATA%\Temp\wheel_flash_build`. The `Debug/` makefiles are now current (CCU6, steer_filter listed), so the sed/subdir.mk steps in §10 are no longer needed.
- **Generate the real `board_config.h`** from ROS (that gives the real CONFIG_HASH) once the board YAMLs are complete.
- **Bench checks:** steering angle sign, gyro sign and quad direction vs the AS5600, which switch is left/right, current-sensor scaling.
- **Review PDF findings left out on purpose** (the user doesn't want them): early IWDG, Default_Handler, SysTick motor cut, MCP2515 overflow/OPMOD check, RTR rejection, DIR-reversal dead time, limit resend.

## 11b. CAN dropout fix + I2C changes: ALL FOUR wheels (BR 2026-12-11, rolled out to FR/FL/BL 2026-12-12)
- **Problem:** CAN stops for good on a wheel node while the drive motor draws real current. The loop keeps running, and I2C errors happen at the same time. Cause: the MCP2515 is reset or its mode is corrupted (supply dip, ground bounce or EMI). The old code checked only bus-off, every 200 ms, so it never saw this. Full analysis and the hardware test list: `CAN_Dropout_Diagnostic.pdf`.
- **First made on BR, then copied to FR (`_1_`), FL and BL on 2026-12-12.** The files are `CANSPI.c/.h`, `MCP2515.c/.h`, `main.c`, `mobility_peripherals.c/.h` and `stm32f4xx_hal_msp.c`. Each `.ioc` also got `I2C1.ClockSpeed=50000`. `diff -rq Core/`: only `board_config.h` differs.
- **What changed:**
  - `CANSPI_HealthCheck()` runs every 10 ms. It reads 7 registers from 0x28 in one SPI transaction (CNF3..CANSTAT). Failures are recorded by reason in `canspi_health_fail[]`, with snapshots in `canspi_health_first[]` and `canspi_health_last[]`.
  - `CANSPI_Recover()` re-inits fast (2-pattern self-test, no `HAL_Delay(5)`, up to 3 tries, SPI re-init after HAL errors). It does **not** stop the motors and does **not** flush RX.
  - TXB0 un-ACKed on 5 sends in a row counts as a failure (TX_STUCK).
  - The SPI_debug LED shows the live health, and blinks off for 200 ms after each recovery.
  - The UART line gets `canrec=`/`why=`.
  - SPI2 pins run at MEDIUM speed (set in the USER CODE block of the SPI2 MspInit).
  - Test flags: `CAN_FAULT_INJECT` and `MCP2515_CLKOUT_TEST`, both 0 in normal use.
- **I2C changes (2026-12-12; the user chose to make them all at once):**
  - The I2C1 clock is 50 kHz instead of 100 kHz: `main.c` MX_I2C1_Init, plus `I2C1.ClockSpeed=50000` in the .ioc.
  - `i2c_apply_filters()` turns on the analog filter and a digital filter of 8 (about 220 ns at a 36 MHz PCLK1). It runs at init and after every `i2c_bus_recover()`, because the SWRST in HAL_I2C_Init clears FLTR.
  - PB6/PB7 run at LOW speed (set in the USER CODE block of the I2C1 MspInit).
  - New counters, captured before the recovery wipes `hi2c1.ErrorCode`:
    - `i2c_fail_as` / `i2c_fail_bno`, `i2c_nack_as` / `i2c_nack_bno`;
    - `i2c_timeout_count`, `i2c_start_fail`, `i2c_start_busy`;
    - `i2c_last_err_code`, `i2c_last_fail_state`, `i2c_last_fail_dev`;
    - `i2c_recover_count`, `bno_reinit_tries` / `bno_reinit_ok`.
  - The UART line gets `nack=` and `to=`.
  - The I2C1 EV/ER IRQs are still off, so a data-phase BERR/ARLO shows up only as a 20 ms step timeout.
- **TEST build, BR only (2026-12-12): IMU removed.** It is kept **only as a hex**, and the source has been reverted.
  - The hex is `Blackpill_Wheel_Node_BR_F401/Blackpill_Wheel_Node_BR_F401_no_IMU.hex` (also in `wheel_flash/`).
  - In that build the BNO055 is held in reset, never initialised and never read; I2C carries the AS5600 only; the KF gets no gyro updates; the I2C LED shows `as_ok` alone.
  - The build had the IMU code behind `#if IMU_ENABLED` / `IMU_ENABLED 0` in `mobility_peripherals.h`, and IMU_RST was held low in `main.c`. To recreate it, redo those `#if` blocks.
  - Afterwards BR's `main.c` and `mobility_peripherals.c/.h` were restored from FR. All four `Core/` trees again differ only in `board_config.h`, and BR's rebuild is byte-identical to its `_canfix_i2c50k.hex`.
- **Folder with the current flash set:** `wheel_flash/wheel_nodes_canfix_i2c50k/` holds the 4 hex files `Blackpill_Wheel_Node_{1,FL,BR,BL}_F401_canfix_i2c50k.hex` (CAN fix + I2C changes, with the IMU).
- **Hex files (current):** `wheel_flash/Blackpill_Wheel_Node_{1,FL,BR,BL}_F401_canfix_i2c50k.hex` (CAN fix + I2C changes). Built in `%LOCALAPPDATA%\Temp\wheel_all_canfix_i2c_build`: 0 warnings and 0 errors on all four.
- **Older BR-only hex files:** `..._BR_F401_canfix.hex` (CAN fix only, I2C at 100 kHz) and `..._BR_F401_canfix_TEST_faultinject_clkout.hex` (both test flags set to 1, I2C at 100 kHz). The plain `..._F401.hex` files are the firmware from before these changes.

## 12. Hardware facts confirmed by the user (2026-12-10)
- DIR pairing as coded is correct: steering = TIM5 CH3 + PA5, drive = TIM5 CH4 + PA4. Ignore the .ioc labels. (Still true for the right wheels; the left wheels were changed on 2026-12-14, see §3.)
- PA8 powers or enables the MCP2515. It is needed. Do not change it or drive it low.
- MCP2515 crystal: 8 MHz on all wheel boards. Pi CAN bus: 500 kbit/s.

## 13. Wrist nodes (`Blackpill_Wrist_Node_F401`, F411 `Blackpill_Wrist_Node`), audit 2026-12-15
- Node 9 on can1. Contract: ROS `configs/can/classes/wrist.yaml` (feedback type 2 = quad_1, quad_2 uint16 counts + acs_1, acs_2 raw ADC; heartbeat 0 -> reply 1; motors type 18, DLC 4: dir1, pwm1, dir2, pwm2). TIM5 CH3 = motor 1 / DIR1 PA4, CH4 = motor 2 / DIR2 PA5; encoders TIM3 (motor 1), TIM2 (motor 2).
- User confirmed: wrist board is **STM32F401CCU6** (like the wheels) and **PA8 powers the MCP2515** (same as wheels).
- Brought over from the wheels (both wrists, same app code): CANSPI/MCP2515 driver byte-identical to the wheels' (health check every 10 ms + `CANSPI_Recover`), IWDG (`iwdg_start/feed`, main.h EFP), `motors_hard_off()` in fault handlers and Error_Handler, `CAN_FlushRx()` after boot, RX drain with newest-PWM-wins and DLC checks (PWM exactly 4, heartbeat >= 2), SPI2 pins MEDIUM, PA8 high before CAN init, SPI_debug LED recovery blink.
- F401 wrist switched CEU6 -> CCU6 (linker CCUX, .cproject, .mxproject, .ioc, `stm32f401xc.h`). F411 wrist SPI2 /4 -> /16 (main.c + .ioc).
- RPM code (`quad_rpm_update`) stays commented out: ROS expects counts. Current 2 (adc_buf[1], bytes 6-7) is sent.
- Feedback every 20 ms (CAN_TX_PERIOD_MS, 50 Hz) like the wheels, since 2026-12-15 (was 200 ms); ROS wrist.yaml feedback period 0.02 to match (the CAN supervisor checks the rate). TX_STUCK trigger = 5 x 20 ms = 100 ms, same as the wheels.
- Open: node 9 clashes with the link base firmware on can1 (see nodes.yaml comment); `nodes.yaml` wrist chip/crystal still `to_be_confirmed` (chip is stm32f401ccu); `stmcodes_/Blackpill_Wrist_Node_F401` is an old untouched copy; CubeIDE not installed on this PC (2026-12-15), so only a host-gcc syntax check was done.
  - Correction: the toolchain IS here, inside `STM32/STM32CubeIDE_1.17.0/STM32CubeIDE/plugins` (`*gnu-tools-for-stm32.12.3*win32*/tools/bin`, `*make.win32*/tools/bin`). Build a copy of the project with `make -j8 all` in `Debug/`.

- **2026-12-19, supersedes the frames above (both wrist projects):** two motor sensor frames, DLC 8, every 10 ms, same layout as the wheels: **type 12 = left** (motor 1, ROS `wrist_l`, TIM3, `adc_buf[0]`, TXB0), **type 13 = right** (motor 2, `wrist_r`, TIM2, `adc_buf[1]`, TXB1). data0 board time only (no switches), current `adc >> 4`, magnet 0xFFFF, rate -32768. `CANSPI.*` is now the wheels' two-mailbox version. Feedback type 2 and the RPM code are gone; PWM frame and heartbeat unchanged. ROS class `wrist` does not know these frames yet. To check on the bench: encoder/motor pairing (on the wheels CH3 turned out to go with TIM2, not TIM3).

## 14. Link base (LB) nodes (`Blackpill_LB_Node_F401`, F411 `Blackpill_LB_Node`), 2026-12-15
- **Source:** `Downloads/Blackpill_LB_Node.zip` (edited by the team 2026-12-14, on the old code). Its only real change was in `main.c`: **one motor** (TIM5 CH3 + DIR1 PA4, TIM3 encoder) with **two end stops on that motor** (PB2 blocks dir 0, PB10 blocks dir 1). CH4/PA5 and TIM2 are no longer used (still configured in the .ioc, never started). The zip's `.project` is an empty stub and was not taken.
- **Integrated, along with everything the wrist got (§13):** app layer in `lb_peripherals.c/.h` (same in both projects); CANSPI/MCP2515 copied from the wrist (= the wheels' driver); IWDG; `motors_hard_off()` in the fault handlers and Error_Handler; `CAN_FlushRx()` after boot; RX drain where only the newest PWM frame is applied (PWM DLC >= 2, heartbeat >= 2); PA8 high before CAN init; SPI2 pins MEDIUM; SPI_debug LED recovery blink. The old `CAN_FAIL` loop counter is gone (CMD_TTL 200 ms covers it).
- **User decisions (2026-12-15):** the chip is **STM32F401CCU6**, so the F401 project was switched CEU6 -> CCU6 like the wrist; the **node id is 5** (was 11; briefly 8, then the user asked for 5; ROS `base` in `nodes.yaml` still says 8, so it doesn't match yet); feedback every **20 ms** (was 500).
- **CAN frames as the firmware sends/receives them now:** feedback type 2, DLC 4: TIM3 count (uint16), adc_buf[0] (raw). Limit type 10, DLC 2: PB2, PB10 (1 = pressed, sent on change). Heartbeat 0 -> reply 1, DLC 2 (uint16 sum). PWM type 18: data0 dir, data1 pwm; any further bytes ignored.
- F411: SPI2 /4 -> /16 (main.c + .ioc). Its `Debug/` makefiles are stale (they list I2C HAL files the project doesn't have); CubeIDE regenerates them. `lb_peripherals.c` was added to both `Debug/Core/Src/subdir.mk` and `objects.list`.
- Build check (scratch copies): both 0 warnings and 0 errors, text about 25.3 KB.
- **Open (ROS not changed, user's call):** `configs/can/classes/base.yaml` still describes 2 motors: feedback length 6 (quad_1, quad_2, current), 4-byte motors, a 1-byte heartbeat_reply and a 0.01 s feedback period. Nothing is bench-tested yet; `DEBOUNCE_TIME` 20 ms is a placeholder.

- **2026-12-19, supersedes the frames above (both LB projects):** one motor sensor frame, **type 12, DLC 8, every 10 ms**, same layout as the wheels: data0 board time 6 bits + bit 6 PB2 + bit 7 PB10, data1 `adc_buf[0] >> 4`, data2-3 TIM3 count, data4-5 0xFFFF, data6-7 -32768. Feedback type 2, limit type 10 and the commented-out RPM code are gone. Heartbeat, PWM frame and node 5 unchanged. ROS class `base` does not know this frame yet (user: do not touch ROS).

## 15. BL fault hunting build (2026-12-17), BL F401 ONLY
- **Symptom (user):** only BL's CAN fluctuates, only when its drive motor spins. PCB, STM32, drivers and molex were swapped; swapping the drive/steering channels did not move the fault off the drive motor. All 5 CAN nodes (4 wheels + Pi) have the 120 ohm termination on (= 24 ohm total; should be about 60).
- **Added to `Blackpill_Wheel_Node_BL_F401`:** `Core/Src/dbg_trap.c`, `Core/Inc/dbg_trap.h`, hooks in `main.c` and `stm32f4xx_it.c`. So BL's `Core/` now differs from the other three on purpose. `DBG_TRAPS 0` gives a binary identical to the normal firmware (checked). Both builds: 0 warnings. Not bench-tested.
- **Use:** one hardware breakpoint on the `__NOP()` in `dbg_trap_hit()`; Live Expressions `dbg_bb`, `dbg_halt_mask`. `dbg_bb` is `noinit` RAM: it keeps the reset cause, last main-loop stage and 16 events across resets. Reasons are listed in `dbg_trap.h`. UART prints a `RESET cause=...` line at boot.
- With a debugger attached a trap zeroes both PWMs before halting; without one it only records. It also adds a PVD interrupt (3V3 < about 2.9 V) and reads TEC/REC/EFLG every 10 ms.
- **Symmetry check 2026-12-17 (before this change):** the four F401 projects are identical except `board_config.h`. `COMMAND_TIMEOUT_MS` is 5000 on BL, 1000 on FR/FL/BR. The Debug elf files matched the source.
- **Bench results (user, 2026-12-17):** termination fixed, fault remains. BL board + driver on FL's motor: FAILS; FL board + driver on BL's motor: works. So the motor is cleared; the fault is in BL's board / driver / wiring between them / supply feed. Unplugging the drive encoder and limit switches did not help; CAN port/cable swap done. Other wheels stay clean. Jumpers from board to driver worked perfectly once, JST brought the fault back, later jumpers failed too. The motor stops before the 5 s TTL, so an STM32 reset is suspected (not yet confirmed with `dbg_bb.reset_cause`). Still to do: separate logic supply, scope.

## 16. Gripper nodes (`Blackpill_Gripper_Node_F401`, F411 `Blackpill_Gripper_Node`), step 1, 2026-12-19
- App layer in `gripper_peripherals.c/.h` (same in both projects), main loop / boot / IWDG / fault handlers as on the wrist (§13), CANSPI/MCP2515 = the wheels' driver. Node **10**. One N20 motor (TIM5 CH3 PA2, DIR1 PA4) and one servo (TIM9 CH2 PA3, 50 Hz).
- **ROS main has no gripper** (removed 2026-12-15, b9b41ce9; `configs_check` refuses the word outside firmware). Layouts below are the user's decisions (2026-12-19), ROS has to be given them.
- RX: **type 18, DLC exactly 3: dir, pwm, servo** (servo 0-255 -> 1000-2000 us); type 0 heartbeat -> reply type 1, DLC 2. Filters: only these two ids. Start (20) and sensor check (31) are gone.
- TX every 10 ms, general DLC 8 layout: **type 12** = TIM2 count + PB0 current (TXB0), **type 13** = TIM3 count + PB1 current (TXB1); switch bits 0 (user: PB2/PB10 not wired), magnet 0xFFFF, rate -32768.
- 200 ms without a command: motor off, servo holds (no timeout on the servo; the old loop counter that cut its pulse is gone).
- Fixed on the way: duty was scaled to 0-999 although TIM5 counts to 255 (full power from byte 66 up); PA8 was never set high; F411 SPI2 /4 -> /16.
- F401 linker scripts cut to 64K RAM / 256K flash (was 96K/512K, CEU6), which fits a CCU6 and a CEU6. The .ioc/.cproject still say CEU6; chip not confirmed by the user.
- F411 `Debug/` makefiles list I2C HAL files the project doesn't have: CubeIDE regenerates them. Builds in scratch copies: 0 warnings. Not bench-tested.
