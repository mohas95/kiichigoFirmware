# kiichigoFirmware

Setpoint-streaming stepper motion control for the RP2040 / RP2350, built for robots.

The host computer (PC, Raspberry Pi, ROS node, ...) plans the motion: kinematics, trajectories,
reacting to sensors. It **streams absolute joint positions at a fixed rate**. The Pico turns
that stream into smooth, synchronised step pulses, and it alone handles everything that has to be
real-time or safe: step timing, velocity and acceleration limits, limit switches, homing, soft
limits, and stopping safely if the host goes quiet.

This repository contains three things:

| Part | Path | What it is |
|---|---|---|
| **kiichigo_motion** | `lib/kiichigo_motion/` | The generic, reusable C++ library. Drop it into any Pico SDK project. |
| **kiichigo firmware** | `firmware/` | The library configured for the kiichigo board: 3 × TB67S128FTG, limit switches on an MCP23S17. |
| **Python host package** | `host/python/` | `kiichigo.Controller`: connect, home, move, stream trajectories. |

Plus `tests/`: native unit tests and a **real-time simulator**, so you can run host code with no hardware.

> **Maintaining or changing the code?** Read [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): a
> detailed walkthrough of every part, with diagrams, a cookbook and the invariants to keep.
> The history of changes is in [CHANGES.md](CHANGES.md).
>
> **Board hardware** (kiichigo motherboard rev 2.0): schematic, pin map and the full
> host-to-motor signal chain are in [docs/hardware/](docs/hardware/kiichigo_board.md).

---

## Contents

1. [How it works](#how-it-works)
2. [Quick start](#quick-start)
3. [First power-up checklist](#first-power-up-checklist)
4. [Concepts](#concepts): units, streaming, states, limits, homing
5. [Python host API](#python-host-api)
6. [Using the library in your own project](#using-the-library-in-your-own-project)
7. [Configuration reference](#configuration-reference)
8. [Protocol reference](#protocol-reference)
9. [Testing and the simulator](#testing-and-the-simulator)
10. [Limitations and roadmap](#limitations-and-roadmap)

---

## How it works

```
 HOST (PC / Pi / ROS)                     PICO
 ───────────────────                      ──────────────────────────────────────────────────────
 planner / IK / teleop                    core 0                         core 1
        │                                 ┌──────────────┐   setpoint   ┌──────────────────────┐
        │ positions every 10 ms           │  HostLink     │──── queue ──▶│ servo loop  (1 kHz)  │
        ▼                                 │  - decode     │   command    │  - commands / states │
 kiichigo.Controller ──── USB CDC ───────▶│  - dispatch   │──── queue ──▶│  - read switches     │
        ▲          binary frames          │  - STATUS     │              │  - interpolate stream│
        │                                 │  - ACK/EVENT  │◀─── events ──│  - vel/acc/soft limit│
        └─────────────────────────────────│              │◀─── status ──│  - homing, watchdog  │
             STATUS 50 Hz, ACKs, EVENTs   └──────────────┘   snapshot   │          │ rate      │
                                                                         │          ▼           │
                                                                         │ step tick (40 kHz)   │
                                                                         │  DDA → STEP/DIR pins │
                                                                         └──────────────────────┘
```

- **Core 1 runs only motion.** A timer interrupt runs the step generator every 25 µs. A
  busy loop runs the servo every 1 ms: it executes commands, polls limit switches,
  interpolates the setpoint stream, enforces limits and sets each joint's step rate. USB
  traffic or anything else on core 0 can never delay a step or a limit-switch check.
- **Core 0 runs the host link.** It decodes frames, queues setpoints and commands, and sends
  ACKs, events and a STATUS report every 20 ms.
- The cores share **lock-free queues** and a **seqlock status snapshot**, with no mutexes.
- **One step generator drives all joints from the same clock** (a DDA / phase accumulator per
  joint), so joints are synchronised by construction.
- The step-interrupt code is placed in **SRAM**, so flash cache misses can't add jitter.

## Quick start

### 1. Build and flash the firmware

Requirements: the Pico SDK 2.1.x toolchain (the Raspberry Pi Pico VS Code extension installs everything).

```bash
git clone git@github.com:mohas95/kiichigoFirmware.git
cd kiichigoFirmware
cmake -S . -B build            # board defaults to pico2_w (set -DPICO_BOARD=pico for RP2040)
cmake --build build -j
```

Hold BOOTSEL, plug in the Pico and copy `build/firmware/kiichigoFirmware.uf2` onto it. It
boots **Disabled**: drivers in standby, nothing moves until the host says so.

### 2. Install the Python package

```bash
pip install -e host/python      # installs `kiichigo` + pyserial
```

### 3. Talk to it

```python
from kiichigo import Controller

with Controller("/dev/ttyACM0") as ctl:      # Windows: "COM5"
    print(ctl.joint_names)                   # ['x', 'y', 'z']
    ctl.enable()                             # energise the motors
    ctl.home()                               # home every joint that has homing configured
    ctl.move_to({"x": 50, "y": 20})          # smooth point-to-point move (mm)
    ctl.disable()
```

Or run an example: `python3 host/python/examples/home_and_move.py /dev/ttyACM0`.

### No hardware? Use the simulator

```bash
cmake -S tests -B build-tests && cmake --build build-tests
./build-tests/kiichigo_sim                  # prints: serial port: /dev/pts/5
python3 host/python/examples/home_and_move.py /dev/pts/5
```

The simulator runs the **same** `MotionCore` and `HostLink` code as the firmware, in real time,
with simulated motors and limit switches (Linux/macOS).

## First power-up checklist

Check your board against [docs/hardware/kiichigo_board.md](docs/hardware/kiichigo_board.md)
(pin map, switch wiring, driver headers). Several values in `firmware/main.cpp` are marked **ASSUMED**. They were inferred from the old
code and must be checked against your machine before you trust homing:

1. **Units and steps_per_unit.** Joints are in **millimetres**. x and y assume a 20-tooth pulley
   on a 3 mm pitch belt (60 mm/rev). z assumes a 2 mm lead screw. All use 200 steps/rev at 1/16
   microstepping (`kStepMode`). If a commanded 10 mm move isn't 10 mm, fix `kBeltMmPerRev` / `kScrewMmPerRev`.
2. **Direction.** With the motors enabled, use `ctl.set_position({"x": 0})` and then
   `ctl.move_to({"x": 5})`. If x moves toward its switch, the axis is inverted: flip its sign in
   `kXDir` / `kYDir` / `kZDir` in `firmware/main.cpp`. Repeat for each joint. **Do this before
   homing.** (Verified on the machine: x as wired, y and z inverted.)
3. **Homing direction.** The switches are assumed to be at the **min** end (`direction = -1`).
4. **max_travel.** Homing gives up after this distance. Set it a little longer than the axis.
5. **Soft limits.** These are off until you know your travel. When you enable them, keep
   `min_position` *above* the switch trigger point (e.g. 1 mm), or clamped motion will hit the
   switch and raise an alarm.
6. **Driver settings.** Motor noise and smoothness also depend on the TB67S128FTG's decay mode,
   Active Gain Control and current limit, which are set on the board, not in firmware. See
   [docs/hardware/kiichigo_board.md](docs/hardware/kiichigo_board.md#33-driver-settings-that-affect-noise-and-smoothness).
7. **Speeds.** The limits are conservative to start: x/y 100 mm/s and 300 mm/s², z 5 mm/s and 25 mm/s².

## Concepts

### Joint units

Every position, velocity and acceleration (in config, on the wire, in Python) is in **joint
units**, which you choose per joint: mm, degrees, radians, revolutions. The only place units
meet motor steps is `JointConfig::steps_per_unit` (microstepping included). A negative value
inverts the joint.

### Setpoint streaming

The host sends `SETPOINT` messages carrying an **absolute target for every joint**, one every
`stream_period` (default 10 ms = 100 Hz). The controller:

1. **Buffers** `stream_prefill` setpoints (default 3) before starting. This absorbs USB and OS
   jitter at the cost of latency (3 × 10 ms = 30 ms).
2. **Interpolates** between consecutive setpoints at 1 kHz along a monotone cubic curve, with
   velocity feed-forward. Velocity is continuous across setpoints and the curve never swings
   past them, so motion is smooth even though setpoints arrive at 100 Hz.
3. **Clamps** the result to each joint's `max_velocity`, `max_acceleration` and soft limits. If
   the host asks for something impossible, the controller lags behind; it never jumps.

Because positions are **absolute**, a lost or late setpoint costs one sample, never a permanent
offset.

The **first setpoint** of a stream must be within `max_start_error` of the joint's current
position. Otherwise the stream is rejected (event `SETPOINT_REJECTED`, reason `START_TOO_FAR`).
This protects against streaming in the wrong coordinate frame. Use `move_to()` to get to the
start of a trajectory first.

**Ending a stream:**
- `stop(drain=True)` plays out everything queued, then settles exactly on the last setpoint.
  `Controller.stream()` and `move_to()` do this for you.
- `stop(drain=False)` decelerates now (at max acceleration) and discards the queue.
- **If the host just goes silent**, the buffer empties. The controller holds the last target
  (event `STREAM_UNDERRUN`); if nothing arrives for `watchdog_timeout` (100 ms) it decelerates
  to a stop (event `WATCHDOG_STOP`). An unplugged cable or a crashed script stops the robot.

An occasional `STREAM_UNDERRUN` means the host was late with a setpoint. The controller briefly
holds position and resumes when data arrives. Frequent underruns mean the host can't keep up:
raise `stream_prefill`, or lower the rate with `set_stream_period()`.

### State machine

| State | Meaning | Drivers | Leaves via |
|---|---|---|---|
| `DISABLED` | Boot state. Motors de-energised. | off | `ENABLE 1` → IDLE |
| `IDLE` | Holding position, waiting. | on | setpoints → RUNNING, `HOME` → HOMING, `ENABLE 0` → DISABLED |
| `RUNNING` | Playing the setpoint stream. | on | `STOP` / drain end / watchdog → STOPPING or IDLE |
| `HOMING` | Running the homing sequence. | on | done → IDLE, `STOP` → STOPPING |
| `STOPPING` | Decelerating to rest. | on | stopped → IDLE |
| `ALARM` | Halted by a fault. Rejects motion. | unchanged | `CLEAR_ALARM` → IDLE (or DISABLED) |

`ESTOP` → ALARM from any state. **Disabling while moving is refused** (`BAD_STATE`): stop first.

Alarms stop **instantly** (no deceleration), so steps may be lost. Any joint that was moving
loses its *homed* flag and must be re-homed (or `set_position`'d).

### Limit switches

Each joint can have a `min_switch` and/or a `max_switch`. They are polled every servo cycle
(1 ms) and debounced over `switch_debounce` samples (3 ms).

- A pressed switch **blocks motion toward it**. Motion away from it is always allowed, so you
  can always drive off a switch.
- Moving into a pressed switch while RUNNING, STOPPING or HOMING raises an
  **`LIMIT_SWITCH` alarm**: everything halts and you must `clear_alarm()`. While IDLE it is just
  blocked.

### Homing

`home()` runs this sequence for each requested joint at the same time (shown for `direction = -1`):

```
 seek fast  ◀──────────── until switch pressed (fails after max_travel)
 decelerate
 back off   ──────────▶   until released, then `backoff` further
 locate     ◀── slow ──   until pressed again  → position := home_position  (precise)
 move off   ──────────▶   to home_position + backoff, then HOMED
```

After homing, a joint rests `backoff` away from its switch. Joints with `requires_homing = true`
refuse streams (`NOT_HOMED`) until they are homed, or until you declare their position with
`set_position()` (useful for joints without switches).

### Soft limits

With `soft_limits = true`, once a joint is homed, every setpoint is clamped to
`[min_position, max_position]` (reported once per stream with `SOFT_LIMIT_CLAMPED`). The
controller also brakes in time so it can't coast past a limit.

## Python host API

```python
from kiichigo import Controller, State, AlarmError

ctl = Controller("/dev/ttyACM0", on_event=lambda e: print(e.describe()))

ctl.info                 # joints (names, limits), stream period, buffer size ...
ctl.status               # latest STATUS: state, positions, velocities, homed, switches
ctl.wait_status()        # block for the next STATUS
ctl.ping()               # round-trip time (s)

ctl.enable() / ctl.disable()
ctl.home()  /  ctl.home(["z"])
ctl.set_position({"x": 0.0})            # declare position, marks homed (Idle/Disabled)
ctl.move_to({"x": 50, "z": 3})          # minimum-jerk move; duration from joint limits
ctl.move_to([10, 10, 1], duration=2.0)

# Any trajectory: a function of time returning absolute positions
ctl.stream(lambda t: [50 + 20 * math.sin(t), 40, 3], duration=10.0)

ctl.stop()  /  ctl.stop(drain=True)
ctl.estop();  ctl.clear_alarm()
ctl.set_stream_period(0.005)            # 200 Hz (Idle/Disabled only)
```

- Commands block until the controller ACKs them, and raise `CommandError` on refusal (e.g.
  `BAD_STATE`, `NOT_HOMED`).
- `stream()` sends on an absolute schedule and nudges its rate using the controller's buffer
  level. This keeps the buffer from slowly emptying or overflowing due to clock drift between
  host and Pico. It raises `AlarmError` if an alarm happens mid-stream.
- Positions are a list in joint order, or a `{name: value}` dict (missing joints keep their
  current position).
- **Live control** (teleop, closed loop): call `send_setpoint(positions)` yourself exactly once
  per `ctl.info.stream_period_us`, and `stop(drain=True)` when finished.

See `host/python/examples/`: `home_and_move.py`, `stream_circle.py`, `monitor.py`.

## Using the library in your own project

```cmake
# your CMakeLists.txt (Pico SDK project)
add_subdirectory(path/to/kiichigo_motion)
target_link_libraries(my_robot kiichigo_motion)
pico_enable_stdio_usb(my_robot 1)
```

```cpp
#include "pico/stdlib.h"
#include "kiichigo/core/HostLink.h"
#include "kiichigo/core/MotionCore.h"
#include "kiichigo/pico/Inputs.h"
#include "kiichigo/pico/Runtime.h"
#include "kiichigo/pico/StepDirDriver.h"
#include "kiichigo/pico/UsbCdcStream.h"

int main() {
    stdio_init_all();

    // Objects used by core 1 must live forever: make them static.
    static kiichigo::pico::StepDirDriver shoulder_drv(/*step*/2, /*dir*/3, /*enable*/4);  // e.g. TMC2209
    static kiichigo::pico::GpioInput shoulder_min(/*pin*/10);                          // switch to GND

    static kiichigo::JointConfig joints[1];
    joints[0].name = "shoulder";
    joints[0].driver = &shoulder_drv;
    joints[0].steps_per_unit = 200 * 16 * 5 / 360.0f;   // 1/16 microstep, 5:1 gearbox, degrees
    joints[0].max_velocity = 90;                         // deg/s
    joints[0].max_acceleration = 360;                    // deg/s^2
    joints[0].min_switch = &shoulder_min;
    joints[0].homing.enabled = true;
    joints[0].homing.seek_velocity = 20;
    joints[0].homing.locate_velocity = 2;
    joints[0].homing.backoff = 3;
    joints[0].homing.home_position = -90;                // switch is at -90 deg
    joints[0].requires_homing = true;

    kiichigo::ControllerConfig cfg;                      // defaults are a good start

    static kiichigo::MotionCore core(cfg, joints, 1);
    if (core.begin() != nullptr) { /* config error: report it */ }

    static kiichigo::pico::UsbCdcStream usb;
    static kiichigo::HostLink link(core, usb);
    kiichigo::pico::run(core, link);                     // core 1: motion, core 0: host link
}
```

**Extending it.** The three hardware interfaces live in `include/kiichigo/hal/`:

| Interface | Implement it for | Shipped implementations |
|---|---|---|
| `StepperDriver` | a driver chip | `StepDirDriver` (generic STEP/DIR/EN), `TB67S128FTG` |
| `DigitalInput` | a switch source | `GpioInput`, `Mcp23s17Input` |
| `ByteStream` | a host transport | `UsbCdcStream` (UART / TCP are easy to add) |

Rules for your implementations: `step_high`/`step_low`/`set_direction` run inside the 40 kHz
interrupt, so make each one a single GPIO write (mark it `KIICHIGO_HOT`, from
`kiichigo/core/Platform.h`, to keep it in RAM). `DigitalInput::read()` runs at 1 kHz on core 1.
A short SPI transaction is fine there.

**Don't `printf`** in firmware that uses `UsbCdcStream`: the protocol is binary, and stray text
would corrupt frames.

If you'd rather keep core 0 for your own work, call `kiichigo::pico::start_motion_core(core)` and
call `link.poll(time_us_64())` from your own loop instead of `run()`.

## Configuration reference

### `ControllerConfig`

| Field | Default | Meaning |
|---|---|---|
| `step_period_us` | 25 | Step generator tick. Max step rate per joint = 1 / (2 × tick) = 20 kHz. |
| `servo_period_us` | 1000 | Servo, interpolation and switch-polling period. |
| `stream_period_us` | 10000 | Expected time between setpoints (changeable at runtime). |
| `stream_prefill` | 3 | Setpoints buffered before playback starts (latency vs jitter tolerance). |
| `watchdog_timeout_us` | 100000 | Starved this long while RUNNING → decelerate to a stop. |
| `position_gain` | 50 | Position-error correction (1/s) on top of velocity feed-forward. |
| `status_period_us` | 20000 | STATUS report period. |
| `switch_debounce` | 3 | Consecutive servo samples needed to change a switch state. |
| `clear_homed_on_disable` | true | De-energised steppers can be moved by hand, so forget homing. |

### `JointConfig`

| Field | Meaning |
|---|---|
| `name` | Shown to the host (≤ 16 chars). |
| `driver` | `StepperDriver*`. |
| `steps_per_unit` | Motor steps (with microstepping) per joint unit. Negative inverts. |
| `max_velocity`, `max_acceleration` | Hard limits on everything the joint does. |
| `soft_limits`, `min_position`, `max_position` | Enforced once homed. Keep them inside the switches. |
| `min_switch`, `max_switch` | Optional `DigitalInput*`. |
| `homing` | See below. |
| `requires_homing` | Refuse streams until homed or `set_position`'d. |
| `max_start_error` | The first setpoint of a stream must be this close to the current position. |

### `HomingConfig`

| Field | Meaning |
|---|---|
| `enabled` | Joint can be homed. |
| `direction` | −1: toward `min_switch`, +1: toward `max_switch`. |
| `seek_velocity` | Fast approach and back-off speed. |
| `locate_velocity` | Slow, precise second approach. |
| `backoff` | Distance to clear the switch, and the final rest offset. |
| `home_position` | Position assigned at the switch trigger point. |
| `max_travel` | Fail (`HOMING_FAILED` alarm) if the switch isn't found within this. |

`begin()` validates all of this, e.g. that `max_velocity` is reachable by the step generator
and that homing has a switch on the correct side. The kiichigo firmware blinks the fan if
validation fails.

## Protocol reference

The Python package implements all of this. You only need this section to write a host in
another language.

**Framing.** Each message is `COBS(payload ‖ crc16) ‖ 0x00`. The `0x00` byte separates frames,
and a receiver that joins mid-stream resyncs at the next one. CRC is CRC-16/CCITT-FALSE (poly
0x1021, init 0xFFFF), appended little-endian. `payload[0]` is the message id. All integers and
`f32` values are little-endian. `n` = number of joints. Max payload 400 bytes.

**Host → controller**

| Id | Name | Body | Reply |
|---|---|---|---|
| 0x01 | PING | u32 token | PONG |
| 0x02 | GET_INFO | (none) | INFO |
| 0x10 | ENABLE | u8 on | ACK |
| 0x11 | HOME | u8 joint_mask (0 = every homeable joint) | ACK, then EVENTs |
| 0x12 | SET_POSITION | u8 mask, f32[n] | ACK |
| 0x13 | STOP | u8 drain | ACK |
| 0x14 | ESTOP | (none) | ACK |
| 0x15 | CLEAR_ALARM | (none) | ACK |
| 0x16 | SET_STREAM_PERIOD | u32 period_us | ACK |
| 0x20 | SETPOINT | u16 seq, f32[n] | none (see STATUS.last_seq) |

**Controller → host**

| Id | Name | Body |
|---|---|---|
| 0x81 | PONG | u32 token |
| 0x82 | INFO | u8 version, u8 n, u8 queue_capacity, u8 prefill, u32 stream_period_us, u32 servo_period_us, u32 status_period_us, u32 watchdog_us, then per joint: u8 name_len, name, u8 flags, f32 min, f32 max, f32 vmax, f32 amax, f32 max_start_error |
| 0x83 | ACK | u8 command_id, u8 result |
| 0x84 | STATUS | u32 time_us, u8 state, u8 alarm, u16 flags, u16 last_seq, u8 queue_level, u8 enabled, u8 homed_mask, u8 min_switch_mask, u8 max_switch_mask, u8 n, then per joint f32 position, f32 velocity |
| 0x85 | EVENT | u8 code, u8 joint (0xFF = none), f32 value |

**Codes**

- *Result*: 0 OK, 1 BAD_STATE, 2 NOT_HOMED, 3 BAD_ARGS, 4 QUEUE_FULL, 5 START_TOO_FAR, 6 UNKNOWN_COMMAND, 7 BAD_FRAME (sent with command id 0)
- *State*: 0 DISABLED, 1 IDLE, 2 HOMING, 3 RUNNING, 4 STOPPING, 5 ALARM
- *Alarm*: 0 NONE, 1 LIMIT_SWITCH, 2 ESTOP, 3 HOMING_FAILED
- *Event*: 1 ALARM_RAISED (value = alarm), 2 HOMING_JOINT_DONE, 3 HOMING_COMPLETE, 4 STREAM_STARTED, 5 STREAM_UNDERRUN, 6 WATCHDOG_STOP, 7 SETPOINT_REJECTED (value = result), 8 QUEUE_OVERFLOW, 9 STOPPED, 10 SOFT_LIMIT_CLAMPED
- *STATUS flags*: bit0 underrun, bit1 draining, bit2 limit blocking motion
- *INFO joint flags*: bit0 soft limits, bit1 requires homing, bit2 can home, bit3 has min switch, bit4 has max switch

`kiichigo/core/Protocol.h` and `host/python/kiichigo/protocol.py` are the two sources of
truth. Change them together and bump `kProtocolVersion`.

## Testing and the simulator

```bash
# C++ core: 26 tick-accurate simulation tests (tracking, limits, homing, watchdog, protocol)
cmake -S tests -B build-tests && cmake --build build-tests
./build-tests/kiichigo_tests

# Python: protocol tests + end-to-end against the C++ core in the simulator
pip install pytest
KIICHIGO_SIM=build-tests/kiichigo_sim python3 -m pytest host/python/tests -v

# Cross-check: Python decodes frames produced by the C++ HostLink
KIICHIGO_FRAMES_OUT=/tmp/frames.bin ./build-tests/kiichigo_tests
KIICHIGO_FRAMES=/tmp/frames.bin python3 -m pytest host/python/tests/test_protocol.py
```

The core library (`MotionCore`, `HostLink`, framing) includes no Pico SDK headers, which is why
it can be tested on a desktop. Keep it that way: hardware access belongs behind the `hal/` interfaces.

## Limitations and roadmap

- **Infeasible trajectories overshoot.** The controller assumes the host sends a trajectory the
  motors can physically follow. If a stream stops abruptly at speed, as a constant-velocity
  (linear) ramp does, the Pico only sees the stop when it arrives. It then needs its stopping
  distance (speed² / 2 × max_acceleration) to brake, so it overshoots before settling on the
  target. Measured in the simulator on x (300 mm/s²), for a 20 mm linear move:
  0.19 mm at 10 mm/s, 1.1 mm at 25 mm/s, 5.3 mm at 50 mm/s. `move_to()` is not affected
  (0.006 mm, i.e. rounding to the nearest step) because its minimum-jerk profile starts and
  ends at zero velocity. Soft limits and switches still protect the machine. Planned fix,
  host-side only:
  - `Controller.move_linear()`: a trapezoidal profile (accelerate, cruise at constant speed,
    decelerate at the limit) that stops exactly on the target.
  - A feasibility check in `Controller.stream()` that samples the trajectory and warns or
    raises if it needs more velocity or acceleration than a joint allows.
- **Interpolation uses only positions.** The cubic between setpoints infers velocities from
  neighbouring setpoints. Setpoints that also carried the host's velocity would allow lower
  stream rates (a protocol change).
- **Open loop.** Positions are step counts, so there's no encoder feedback. Lost steps go
  unnoticed until the next homing.
- **Step rate** is capped at 20 kHz per joint by the 25 µs timer tick. A PIO step generator
  would raise that a lot and remove the remaining timer jitter.
- The MCP23S17 **interrupt pin** (GPIO 20) is wired but unused; switches are polled at 1 kHz.
- The stream period and prefill are global. All joints share one stream.
- A **ROS 2 `ros2_control` hardware interface** would sit naturally on top of this protocol.

## License

See `LICENSE`.
