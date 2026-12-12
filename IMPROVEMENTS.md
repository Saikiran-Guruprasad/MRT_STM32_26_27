# Blackpill nodes: improvements to do

Nodes covered: Wheel (FR, FL, BR, BL), LB (linear base), Gripper, Wrist.

This list reflects the current state of every `main.c`, re-read after the fixes in this session and your own small edits. Nothing here has been built or run on hardware. "Builds" statements come from reading the code and from `.elf` timestamps.

Priority: **P1** = safety, or the node doesn't do its job; **P2** = robustness (errors in some cases); **P3** = polish.

---

## 0. Already done (don't redo)

| Item | Where |
|---|---|
| `START_NODE` define uncommented (`0b10100`); it was a compile error on all 4 wheel nodes | `Blackpill_Wheel_Node{,_FL,_BR,_BL}/Core/Src/main.c:72` |
| `TIM5.Period` set to 255 in the `.ioc`, so regenerating from CubeMX can't drop PWM to about 25% | `.ioc` of Wheel x4 and LB |
| Debug LED pins fixed: SPI LED = PC14, I2C LED = PC15, matching `main.h` | Wheel x4 (`main.c:547,550`), LB (`main.c:399`) |
| Gripper servo moved to TIM9 CH2 (PA3) at 50 Hz, with a 1–2 ms pulse | `Blackpill_Gripper_Node/Core/Src/main.c` |
| Gripper N20 direction: optional `data2` byte drives PA4, PWM zeroed on a direction change | `Blackpill_Gripper_Node/Core/Src/main.c` |
| LB comms-loss stop: you re-enabled the loop-pass TTL block (`main.c:359-363`) | LB (your edit; see 1.1 for a bug in it) |

**Please confirm:** the committed wheel `START_NODE` was `0b10000`; the file now has `0b10100`, the same as LB, Gripper and Wrist. Check the RPi sends `0b10100`.

**Build first.** Wheel FR was last built 09-09 (before your later edits). Wheel FL/BR/BL and the Gripper have never been built. LB and Wrist `.elf` files predate your latest edits to LB. Do a clean build of all seven before anything else.

---

## 1. P1: critical

### 1.1 LB: TTL trip leaves `cur_dir` out of sync with the DIR pin (new, found in the re-read)
In `Blackpill_LB_Node/Core/Src/main.c:359-363` the TTL block zeroes PWM, writes PA4 low and sets `start_node = false`, but doesn't reset `cur_dir`. If the carriage was last commanded in direction 1 (`cur_dir == 1`), then after recovery the first command with `dir = 1` sees `dir == cur_dir`, skips the DIR write, and the motor runs in direction 0 (PA4 is still low). The limit-switch logic in the ISR and in `LB_PWM` also uses `cur_dir`, so the wrong switch would protect the motor.
- **Do:** add `cur_dir = 0;` inside the TTL block (one line). The Gripper already does the equivalent with `n20_dir = 0`.
- Cosmetic: the comment above the block still says "TTL disabled for now"; update or remove it.
- The TTL is loop-pass based (`CAN_failed_counter` is `uint16_t`, trips at 10000 passes). It works as written; converting it to milliseconds is in 2.3.

### 1.2 Wheel: boot self-test spins both motors
`Blackpill_Wheel_Node*/Core/Src/main.c` (lines 458-469): at every power-up both motors run at PWM 150 with DIRs high for 2 s, before CAN is up. The wheels will move on the ground at boot.
- **Do:** confirm it is intended. If not, remove it, or only run it when a jumper or pin is set.

### 1.3 Wheel: limit-switch ISR does not stop the motor
The ISR (`main.c:586`) only sets flags and timestamps. The motor stops only when the next PWM command arrives, so if the RPi goes quiet the motor keeps driving into the switch. LB's ISR zeroes PWM directly.
- **Do:** in the wheel `HAL_GPIO_EXTI_Callback`, zero the PWM of the motor driving into the switch, as LB does.
- Related: both wheel motors share `interrupted_left/right`, so the **drive** motor is also blocked by the **steering** limit switches. This looks like copy-paste; confirm whether the drive motor should be gated at all.

### 1.4 Wrist: PWM capped at about 25%
Wrist `TIM5` ARR is 999 but the command byte is 0..255 and is written raw to the compare register (`main.c:383,385`), so full command gives about 25.6% duty. Wheel and LB use ARR 255.
- **Do:** scale (`pwm * 999 / 255`) or set ARR to 255. Skip this only if it is an intentional torque limit.

### 1.5 Wrist: no limit-switch handling
The logic is commented out, and `interrupted_left/right`, `PWM_INTERRUPT` and the EXTI pins are unused. If the wrist has switches, nothing protects it.
- **Do:** decide whether the wrist has switches; if yes, port LB's logic (flags, ISR zeroing, `CAN_PWMInterrupt`).

---

## 2. P2: robustness (so errors in some cases can't hang or hurt it)

### 2.1 Recovery after a CAN-silence watchdog trip (Wheel, Gripper, Wrist)
After `CAN_failed_counter >= CAN_FAIL` the node sets `start_node=false` and waits for any frame. The wake path doesn't reset `CAN_failed_counter`, so the next pass can trip again, and the frame that woke the node is dropped (the first command after recovery is lost).
- **Do:** copy LB's pattern: reset `CAN_failed_counter = 0` after waking, and process the waking frame (LB calls `handle_rx()`, `main.c:369,377`).
- LB already does this correctly.

### 2.2 Retry MCP2515 init (Wheel, Gripper, Wrist)
If `CANSPI_Initialize()` fails at boot (MCP2515 slow to power, SPI glitch), these nodes never retry. Gripper has no bus-off check either.
- **Do:** add LB's `can_health_check()` (`main.c:224`): every 200 ms, `if (!CAN_checker || CANSPI_isBussOff()) CAN_checker = CANSPI_Initialize();`.

### 2.3 CAN bus load, and loop-pass timers (Wheel, LB, Wrist)
Telemetry is sent every 10 main-loop passes. A pass is roughly 150–250 µs, so about 400–700 frames/s per wheel (an estimate, not measured). Four wheels plus LB plus Wrist could saturate a 500 kbps bus, which makes TX drops and delays commands. The comms-loss TTL is also counted in loop passes, so its real duration depends on how long each pass takes.
- **Do:** switch telemetry (and later the TTL) to a `HAL_GetTick()` period (20–50 ms; Gripper already uses 50 ms). Then check `tx_drop_count` with all nodes live.

### 2.4 Waiting for START (Wheel, Gripper, Wrist)
While `start_node` is false the node blocks in `while(!CANSPI_Receive(&rx)){}`: it swallows heartbeats (the RPi gets no reply until it has started the node), and does no bus-off check. Only LB feeds the IWDG and runs the health check in there.
- **Do:** decide whether to answer heartbeats while waiting; keep the health check (2.2) running inside the wait loop.

### 2.5 Add the watchdog (Wheel, Gripper, Wrist)
LB runs the IWDG (about 1 s), so a hang resets the MCU and drops PWM. The other nodes have none.
- **Do:** copy LB's IWDG setup (`main.c:338-345`) and feed it in the main loop and in the START-wait loop.

### 2.6 Limit-switch pins (Wheel, LB, and Wrist/Gripper if wired)
PB2/PB10 are `GPIO_NOPULL` with both-edge EXTI. If a switch is wired without an external pull resistor the pin floats, giving false limit flags and spurious interrupts.
- **Do:** check the wiring for a pull-up or pull-down, or set one in CubeMX.

### 2.7 Direction changes under duty (Wheel, Wrist)
These write the DIR pin while PWM may still be non-zero. Reversing under load stresses the H-bridge.
- **Do:** use LB's order (`LB_PWM`, `main.c:171`): PWM 0, then DIR, then the new PWM.

### 2.8 Limit state at boot (Wheel)
A wheel that powers up while sitting on a switch isn't blocked until an edge occurs. LB reads both pins at boot (`main.c:314-315`).
- **Do:** read PB2/PB10 once during init, as LB does.

### 2.9 Wheel I2C chain (it works; this is hardening only)
`s1..s4` (the return values of `HAL_I2C_Mem_Read_DMA`) are never checked before `i2c_state` advances. If a call returns BUSY or ERROR synchronously, no callback fires and `i2c_state` stays stuck, so the sensor data freezes. A bus error also can't recover, because only `I2C_IT_ERR` is enabled and no I2C error interrupt handler is installed.
- **Do:** check the return value, and reset `i2c_state` to idle on failure (retry next pass); optionally re-init I2C after N failures.

---

## 3. P3: per-node polish

### Wheel (FR, FL, BR, BL)
- The I2C and SPI debug LEDs only ever turn on (never cleared), so they mean "worked once since boot". Make them follow current health, as LB and Wrist do for the SPI LED.
- AS5600 angle is sent high byte then low byte (labelled "LSB to MSB"); BNO055 is sent low then high. Verify against the RPi decoder.
- `SENSORS_CHECK` could report I2C health.
- The edge-pending flag is cleared in the main loop; an edge arriving at the same instant can be lost.

### LB
- **Position drift:** `pos_counts` starts at 0 at power-up, is never re-zeroed at a limit hit (marked TODO), and isn't updated during boot or the START wait. Zero it at the home switch.
- No debounce on limit edges: a bouncing switch sends many `PWM_INTERRUPT` frames (the ISR still stops the motor correctly).
- ADC channel 9 (PB1) is vestigial and floating but is still sent in the frame; remove the channel or the field.

### Wrist
- **Encoder maths:** TIM2/TIM3 count in TI1 mode (x2), but angle and RPM assume x4 (CPR 4000). TIM2 also wraps at 5000, and angle isn't wrapped to 0–360. Use TI12 mode with a filter (as LB's TIM3) and fix the wrap.
- RPM is computed but never sent (dead code): send it or remove it.
- `SENSORS_CHECK` is ignored (the reply is commented out).

### Gripper
- Encoder bytes are the low byte only (matches the Python protocol). TIM2 wraps at 5000, which isn't a multiple of 256, so the low byte glitches at the wrap.
- TX return values are ignored in `CAN_Send_SensorData` and `CAN_Heartbeat`; add a drop counter like the other nodes.
- The sensor-check reply reuses the normal sensor frame ID.
- PB2/PB10 EXTI is enabled with no callback: harmless, but disable it in the `.ioc` if the pins aren't wired.
- The new TIM9 servo setup (`Servo_Init`) lives in `USER CODE`, so it survives CubeMX regeneration, but PA3 is still labelled TIM5 CH4 in the `.ioc`; update the `.ioc` to match if you want CubeMX to agree.

---

## 4. Decisions only you can make

| Question | Affects |
|---|---|
| Does the RPi send `START_NODE = 0b10100` (the committed value was `0b10000`)? | Wheel x4 |
| Is the 2 s boot motor spin intended? | Wheel x4 |
| Should the drive motor be blocked by the steering limit switches? | Wheel x4 |
| Is the Wrist's 25% PWM an intentional torque limit? Does the Wrist have limit switches? | Wrist |
| Should the servo be centred (1500 µs) at boot instead of no signal? Is 1000–2000 µs the right range for your servo? | Gripper |
| Does the RPi send the new optional `data2` direction byte (dlc 3)? | Gripper, RPi code |
| OK to convert loop-pass timers to ms-based (telemetry, TTL)? | Wheel, LB, Wrist |

---

## 5. Not recommended / left alone

- **Driver (`MCP2515.c`/`CANSPI.c`):** `MCP2515_Initialize()` only checks that the SPI peripheral is ready and never resets the chip, and `HAL_SPI_*` return values are ignored. Both are low risk here (init sets config mode, SPI isn't used from an ISR), so the driver is left alone.
- **Wheel I2C:** it worked in your tests and your setup is unchanged from the committed version, so only the hardening in 2.9 is listed.
- **Do not regenerate code from CubeMX** without re-checking `TIM5` Period (wheel/LB are 255 in `main.c` and now in the `.ioc`; the Wrist and Gripper `main.c` and `.ioc` agree on 999).

---

## 6. Test checklist (bench)

1. Clean build of all 7 projects in CubeIDE: zero errors.
2. **Comms loss:** while a motor runs, unplug CAN. It must stop. Plug back in, send START, and confirm it recovers. For LB, do this once with the carriage last moving in direction 1 and confirm the next direction-1 command drives the right way (see 1.1).
3. **Limit switches:** hold each one; only the blocked direction drives to 0 and the opposite direction still drives. Check the `PWM_INTERRUPT` frame.
4. **Servo:** scope PA3 shows 50 Hz and a 1.0 / 1.5 / 2.0 ms pulse at command 0 / 128 / 255; N20 on PA2 is still 1 kHz.
5. **N20 direction:** a 3-byte frame with `data2 = 1` makes PA4 go high with a short PWM dip to 0.
6. **Bus load:** all nodes live; read `tx_drop_count` on each; it should stay at 0.
7. **Wheel I2C:** angle and gyro bytes change while moving the wheel.
8. **Boot:** power-cycle each node on the robot; nothing moves unexpectedly.
