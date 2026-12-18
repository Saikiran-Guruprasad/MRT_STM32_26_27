# CAN messages of the STM32 boards, and what ROS has to change

State: 2026-12-19. Covers the wheel, link base, wrist and gripper firmware in this folder (F401 and F411
versions send the same messages). All projects build without warnings. **Nothing here has been tested on a
board yet.**

The ROS side was compared with `rover_2027` branches `main` (`ebdfd196`) and
`wheel-sensors/ros-and-firmware` (`8307fff0`), called "the wheel-sensors branch" below.

## 1. Basics

- 500 kbit/s, standard 11 bit ids, little endian (low byte first).
- `id = node << 5 | type`
- Every board sends its sensor frames every 10 ms and stops its motors after 200 ms without a motor command.

| Board | Project | Node | Bus in ROS |
|---|---|---|---|
| fr | `Blackpill_Wheel_Node_1` | 1 | can0 |
| fl | `Blackpill_Wheel_Node_FL` | 2 | can0 |
| br | `Blackpill_Wheel_Node_BR` | 3 | can0 |
| bl | `Blackpill_Wheel_Node_BL` | 4 | can0 |
| link base | `Blackpill_LB_Node` | 5 (**ROS says 8**) | can1 |
| wrist | `Blackpill_Wrist_Node` | 9 | can1 |
| gripper | `Blackpill_Gripper_Node` | 10 (**not in ROS**) | can1 |

The F401 version of each project has `_F401` at the end of its name.

### All ids (hex)

| Board | Sensors, type 12 | Sensors, type 13 | Motor command | Heartbeat in | Heartbeat reply |
|---|---|---|---|---|---|
| fr | 02C | 02D | 029 | 022 | 026 |
| fl | 04C | 04D | 049 | 042 | 046 |
| br | 06C | 06D | 069 | 062 | 066 |
| bl | 08C | 08D | 089 | 082 | 086 |
| link base | 0AC | none | 0B2 | 0A0 | 0A1 |
| wrist | 12C | 12D | 132 | 120 | 121 |
| gripper | 14C | 14D | 152 | 140 | 141 |

The wheels also have a sensor check, type 3 (023, 043, 063, 083), see section 3.

## 2. Sensor frame: the same on every board

One frame per motor, 8 bytes, every 10 ms. Raw values only: the boards apply no zero, sign or scale.

| Byte | Content | Type | Not available |
|---|---|---|---|
| 0, bits 0-5 | board time in ms, modulo 64 | 6 bits | |
| 0, bit 6 | limit switch PB2, 1 = pressed (blocks direction 0) | 1 bit | 0 |
| 0, bit 7 | limit switch PB10, 1 = pressed (blocks direction 1) | 1 bit | 0 |
| 1 | current: top 8 bits of the 12 bit ADC reading (`adc >> 4`), 0-255 | uint8 | no marker |
| 2-3 | encoder count, wraps at 65536 | uint16 | |
| 4-5 | AS5600 magnet count, 0-4095 | uint16 | `0xFFFF` = NaN |
| 6-7 | BNO055 gyro X, 1/16 deg/s per count (0.00109083 rad/s) | int16 | `-32768` = NaN |

One step of current is 16 ADC counts, about 13 mV at the pin with a 3.3 V reference. It is **not** amps.

### What each board puts in it

| Board | Type | Motor | Encoder | Current | Switches | Magnet, gyro |
|---|---|---|---|---|---|---|
| wheels | 12 | steering | TIM2 | PB0 | PB2, PB10 | yes |
| wheels | 13 | drive | TIM3 | PB1 | always 0 | NaN |
| link base | 12 | the one motor | TIM3 | PB0 | PB2, PB10 | NaN |
| wrist | 12 | left (`wrist_l`) | TIM3 | PB0 | always 0 | NaN |
| wrist | 13 | right (`wrist_r`) | TIM2 | PB1 | always 0 | NaN |
| gripper | 12 | N20 motor | TIM2 | PB0 | always 0 | NaN |
| gripper | 13 | second encoder and current input | TIM3 | PB1 | always 0 | NaN |

### Example

`02C  A5 0F 40 9C 00 04 CA 01` is the steering of fr: time 37 ms, PB2 free, PB10 pressed, raw current 15,
encoder 40000, magnet 1024 (90 degrees before the zero is taken off), rate 458 counts = 0.50 rad/s.

## 3. Wheels

**Motor command, type 9, exactly 5 bytes**

| Byte | Content |
|---|---|
| 0-1 | drive duty, int16, -1000 to 1000 |
| 2-3 | steering duty, int16, -1000 to 1000 |
| 4 | sequence, 1-255; 0 is the safe frame and stops both motors |

A frame with a duty outside the range is ignored. The limit switches stop the steering on the board, in the
blocked direction only.

**Heartbeat, type 2, 2 bytes in. Reply, type 6, 8 bytes**

| Byte | Content |
|---|---|
| 0-1 | sum of the two request bytes, uint16 |
| 2 | state bits, below |
| 3 | protocol version, **3** |
| 4-5 | config hash, uint16 |
| 6 | last motor command sequence |
| 7 | always 0 |

State bits: 0 restarted (first second after the first reply), 1 PB2 pressed, 2 PB10 pressed, 3 not used,
4 magnet lost for more than 200 ms, 5 motor command timed out.

| Board | fr | fl | br | bl |
|---|---|---|---|---|
| Config hash in the firmware | `0x7623` | `0xDA58` | `0x091B` | `0x49E1` |

**Sensor check, type 3.** Any frame with this id is answered on the same id with 4 bytes: AS5600 status, BNO055
status, BNO055 ok (0 or 1), I2C error count.

## 4. Link base, wrist and gripper

**Motor command, type 18**

| Byte | Link base (2 bytes or more) | Wrist (exactly 4) | Gripper (exactly 3) |
|---|---|---|---|
| 0 | direction | left direction | motor direction |
| 1 | PWM 0-255 | left PWM 0-255 | motor PWM 0-255 |
| 2 | ignored | right direction | servo 0-255 |
| 3 | ignored | right PWM 0-255 | |

Direction is 0 or not 0 (DIR pin low or high). A command of the wrong length is ignored.

- Link base: the switches stop the motor on the board. PB2 blocks direction 0, PB10 blocks direction 1.
- Gripper servo: 0 = 1000 us, 255 = 2000 us. It gets no pulse until the first command. **When commands stop, the
  motor stops and the servo holds its position.**

**Heartbeat, type 0, 2 bytes in. Reply, type 1, 2 bytes:** the sum of the two request bytes, uint16.

These boards send no protocol version or config hash, so ROS cannot tell which firmware is on them.

## 5. What ROS has to change

| Board | Works with ROS today? | Needed |
|---|---|---|
| wheels on `main` | **No.** `main` expects protocol 1 and the old type 4 sensor frame | use the wheel-sensors branch |
| wheels on the wheel-sensors branch | Yes: ids, frames, protocol 3 and hashes match. **Wrong: current and steering zeros** | 5.1, 5.2 |
| link base | **No**, wrong node id | 5.3 |
| wrist | Motors and heartbeat yes, sensors no | 5.4 |
| gripper | **No**, removed from ROS on 2026-12-15 (`b9b41ce9`) | 5.5 |

The edits below are for `configs/can/boards.yaml` of the wheel-sensors branch. Edits 5.1, 5.3 and 5.4 were tried in a
scratch copy: the config loads and the repository's own consistency check finds no problem.

### 5.1 Wheels: steering zeros (do this before driving)

`configs/mobility/calibration.yaml` still has the old zeros, and ROS uses them even though they are marked
`unverified`. With them, a straight wheel reads as far off:

| Wheel | `magnet_zero` in ROS | Measured 2026-12-13 | Straight wheel reads as |
|---|---|---|---|
| fr | 1724 | **811** | -80 degrees |
| fl | 319 | **3466** | -83 degrees |
| br | 3589 | **2148** | -127 degrees |
| bl | 3292 | **989** | +158 degrees |

Enter the measured values, or measure again with `rover calibrate wheel`. Measure again if a magnet or a steering
part was moved since.

### 5.2 Wheels: raw current (ROS and firmware have to change together)

ROS reads byte 1 as a signed value in amps. The boards now send an unsigned raw reading, so ROS shows wrong
amps, and negative ones from raw 129 up. Change the two lines in class `wheel`:

```yaml
motor1.current: {offset: 1, type: uint8, unit: adc}
motor2.current: {offset: 1, type: uint8, unit: adc}
```

**This changes the config hash. Boards with the current firmware are then refused** with "flashed with another
configuration". So in the same step set `CONFIG_HASH` in each wheel's `board_config.h` and flash all four wheels:

| Board | fr | fl | br | bl |
|---|---|---|---|---|
| Hash now | `0x7623` | `0xDA58` | `0x091B` | `0x49E1` |
| Hash after exactly this change | `0xFB9E` | `0xF4F8` | `0x4CE6` | `0xFE22` |

Any other change to the wheel class or a wheel's calibration can give other values: calculate them again from the
final config. Until this is done, do not use the wheel currents in ROS for anything.

Amps are then made in ROS, as `(raw - current_offset) * current_gain` in `calibration.yaml`. The offset is the raw
reading with the motor off, the gain is amps per raw step. Both still have to be measured.

### 5.3 Link base

1. **Node id:** set `node_id: 5` for board `base`, or tell the firmware side to use 8. Nothing works until they match.
2. In class `base`, replace `feedback` and `limit` with:

```yaml
motor1_sensors:
  direction: rx
  type: 12
  length: 8
  period: 0.01
  fields:
    motor1.board_time: {offset: 0, type: uint8, mask: 0x3F, unit: count, range: 64}
    motor1.limit1: {offset: 0, type: uint8, mask: 0x40, unit: pressed}
    motor1.limit2: {offset: 0, type: uint8, mask: 0x80, unit: pressed}
    motor1.current: {offset: 1, type: uint8, unit: adc}
    motor1.encoder: {offset: 2, type: uint16, unit: count}
    motor1.magnet: {offset: 4, type: uint16, invalid: 65535, unit: count, range: 4096}
    motor1.rate: {offset: 6, type: int16, scale: 0.00109083, invalid: -32768, unit: rad/s}
```

3. `heartbeat_reply`: `length: 2` and `sum: {offset: 0, type: uint16, unit: count}`.
4. Leave the 4 byte `motors` frame as it is. The board has one motor and uses the first two bytes, so `base_2` in
   `configs/arm/boards.yaml` does nothing.
5. Both switches now belong to motor 1. Before, the second one was `motor2.limit2`.

### 5.4 Wrist

In class `wrist`, replace `feedback` with `motor1_sensors` (type 12, left) and `motor2_sensors` (type 13, right). Both
have the layout of 5.3, with `motor2.` names in the second. Motor command, heartbeat and node id stay.

For 5.3 and 5.4, code that reads these boards finds the count in `encoder` instead of `angle`, and the current goes
from 0-4095 to 0-255.

### 5.5 Gripper

ROS needs the gripper added back:

1. A class `gripper`: `motor1_sensors` and `motor2_sensors` as on the wrist, the wrist's heartbeat frames, and

```yaml
motors:
  direction: tx
  type: 18
  length: 3
  kind: command
  safe: [0, 0, 128]        # see the warning below
  fields:
    motor1.duty: {offset: 1, type: uint8, full: 255, unit: pwm, sign: {offset: 0}}
    servo: {offset: 2, type: uint8, full: 255, unit: servo}
```

2. A board `gripper`: class `gripper`, `node_id: 10`, `bus: can1`.
3. A new `servo` field. It does not exist today, and the config check refuses the frame without it. It belongs at the
   end of `Stm32BoardCommand.msg`, in `stm32_fields_logic.cpp` (`command_names`, `command_value`) and in the field list
   of `rover_configs` (`board_messages.py`).
4. The rule in `src/tests/tools/lint/configs_check.py` that refuses the word "gripper" has to go.
5. Arm control and teleop need their gripper commands back.

**Warning:** ROS sends the `safe` bytes when commands stop. They always contain a servo position, so 128 moves the
servo to the middle and **can drop what the gripper holds**. ROS should send the last servo position with a stopped
motor instead. If it can't, the firmware needs a way to leave the servo alone, for example by accepting a 2 byte
command.

### 5.6 Tests and other files in ROS

- With 5.1 left out and 5.2 to 5.4 applied, 40 of the 335 tests in `src/tests/unit/config/rover_configs` fail, because
  they hold the old bytes, hashes and parameter files (294 pass, 1 is skipped). They need updating with the change.
  Only this test folder was run.
- `class_frames.py` lists the old `feedback` and `limit` names of `wrist` and `base`.
- Comments say the link base firmware uses node 9 (`configs/README.md`, `configs/arm/README.md`,
  `configs/can/boards.yaml`). It uses 5.
- ROS sends a steering stop frame (type 10, `steer_end`) to the wheels every second. This firmware ignores it: **there
  is no 130 degree stop on the board, only the limit switches.**
- The wheel-sensors branch has its own wheel firmware, `firmware/stm32/wheel_board`, which sends a scaled, signed current.
  It matches that branch's config without 5.2. Choose one of the two and flash it on all four wheels.
- The link base, wrist and gripper firmware in the ROS repository are old versions. Do not flash them.

### Suggested order

1. Agree on the link base node id and on which wheel firmware to use.
2. Correct the steering zeros (5.1).
3. Change the link base and wrist in ROS (5.3, 5.4). This doesn't affect the wheels.
4. Change the wheel current and flash all four wheels in one go (5.2).
5. Add the gripper (5.5).

## 6. To check on the bench

Lift the wheels and keep the power stop in reach.

| Check | Why |
|---|---|
| Turn one motor at a time on the wrist and gripper: does the count change in the right frame? | The encoder to motor pairing is assumed |
| Same for the currents, also on fl and bl | fl and bl have their two PWM outputs swapped, but the current inputs are not: steering and drive current may be swapped there |
| Each motor's direction against its encoder | No signs are applied on the board |
| Raw current with the motors off | This is `current_offset` |
| `candump can0` and `candump can1`: is each sensor id there about 100 times per second? | Confirms node ids and rate |

Bus load, worst case with bit stuffing: about 30 % on can0 for the sensor frames and 100 Hz commands of four wheels.
