# kiichigo_motion: Architecture and Maintainer's Guide

This guide explains **how the code works and why it is built that way**. It is written for
whoever maintains this project. The README explains how to *use* it; this document explains
how to *change* it without breaking it.

This guide covers the generic library and how it is structured. Everything specific to the
kiichigo board (schematic, pin map, the signal chain from host to motor connectors) is in
[hardware/kiichigo_board.md](hardware/kiichigo_board.md).

Read it in order the first time. Later, jump to the section you need. Sections 14 and 15
(the cookbook and the invariants) are the ones to re-read before any change.

**Contents**

1. [The big picture](#1-the-big-picture)
2. [Code map](#2-code-map)
3. [Execution contexts and who owns what](#3-execution-contexts-and-who-owns-what)
4. [Startup sequence](#4-startup-sequence)
5. [The life of a setpoint and a command](#5-the-life-of-a-setpoint-and-a-command), including [how the host and the Pico stay in sync](#keeping-pace-how-the-host-and-the-pico-stay-in-sync)
6. [The step generator (DDA)](#6-the-step-generator-dda)
7. [The servo loop](#7-the-servo-loop)
8. [Stream playback](#8-stream-playback)
9. [State machine, limits and homing](#9-state-machine-limits-and-homing)
10. [Communication: framing, HostLink, cross-core data](#10-communication-framing-hostlink-cross-core-data)
11. [Pico platform layer](#11-pico-platform-layer)
12. [Python host package](#12-python-host-package)
13. [Tests and the simulator](#13-tests-and-the-simulator)
14. [Maintainer's cookbook](#14-maintainers-cookbook)
15. [Invariants and gotchas](#15-invariants-and-gotchas)
16. [Glossary](#16-glossary)

---

## 1. The big picture

### The problem

A stepper motor moves one *step* each time its driver sees a rising edge on the STEP pin.
Smooth motion therefore needs pulses with precise timing, often thousands per second,
for several motors at once, while also watching limit switches and talking to a host
computer. Planning motion for a robot (inverse kinematics, trajectories, reacting to sensors)
needs floating-point power and flexibility that a microcontroller lacks.

### The split

The work is divided by what each side is good at:

```mermaid
flowchart LR
    subgraph HOST["Host computer (Python, ROS, ...)"]
        direction TB
        P["Planning<br/>IK, trajectories,<br/>teleop, sensors"]
        C["kiichigo.Controller<br/>stream positions at 100 Hz"]
        P --> C
    end
    subgraph PICO["Pico (kiichigo_motion)"]
        direction TB
        S["Servo 1 kHz<br/>interpolate, enforce limits,<br/>homing, safety"]
        G["Step generator 40 kHz<br/>STEP / DIR pulses"]
        S --> G
    end
    C -- "absolute joint positions<br/>(USB, binary frames)" --> S
    S -- "status, events, acks" --> C
    G --> M(("motors"))
    SW(("limit switches")) --> S
```

- The **host** decides *where* each joint should be, as a function of time.
- The **Pico** decides *how* to get there physically. It also owns **everything safety
  related**, because the host is not real-time and can crash, lag, or be unplugged.

This is the **setpoint-streaming** model, the same idea `ros2_control` hardware interfaces use.

### Five design principles

These explain most of the decisions in the code. When in doubt, follow them.

1. **Absolute positions on the wire.** A lost message costs one sample, never a permanent
   offset. (The old firmware used relative moves, so every lost command was permanent drift.)
2. **The real-time path is isolated.** Core 1 does only motion. Nothing on core 0 (USB,
   your code) can delay a step pulse or a limit-switch check.
3. **The firmware never trusts the host's numbers.** Every setpoint passes through velocity,
   acceleration, soft-limit and switch checks before it can move a motor.
4. **No locks, no heap.** Cross-core communication uses fixed-size lock-free queues and a
   seqlock. Nothing allocates memory after startup.
5. **The core is portable.** `MotionCore`, `HostLink` and the framing code include no Pico SDK
   headers. They compile on a PC, which is how they are unit-tested and simulated.

---

## 2. Code map

```
kiichigoMotion/
├── CMakeLists.txt                  top-level Pico project: lib + firmware
├── lib/kiichigo_motion/            ── THE LIBRARY ──
│   ├── CMakeLists.txt              targets kiichigo_motion_core / kiichigo_motion
│   ├── include/kiichigo/
│   │   ├── hal/                    interfaces the core needs from hardware
│   │   │   ├── StepperDriver.h       step_high/low, set_direction, set_enabled
│   │   │   ├── DigitalInput.h        read() -> bool (switch pressed?)
│   │   │   └── ByteStream.h          read_byte / write (host transport)
│   │   ├── core/                   portable, no SDK
│   │   │   ├── Types.h               enums (State, Result, EventCode...), Setpoint, Command, Event, Status
│   │   │   ├── Config.h              ControllerConfig, JointConfig, HomingConfig
│   │   │   ├── MotionCore.h          the motion engine
│   │   │   ├── HostLink.h            protocol <-> MotionCore glue
│   │   │   ├── Protocol.h            message ids, ByteWriter/ByteReader
│   │   │   ├── Framing.h             COBS + CRC16 frames, FrameDecoder
│   │   │   ├── SpscQueue.h           lock-free ring buffer
│   │   │   └── Platform.h            KIICHIGO_HOT (RAM placement)
│   │   └── pico/                   Pico implementations of hal/ + runtime
│   │       ├── TB67S128FTG.h, StepDirDriver.h    StepperDriver implementations
│   │       ├── MCP23S17.h, Inputs.h              GPIO expander, DigitalInput implementations
│   │       ├── UsbCdcStream.h                    ByteStream over USB
│   │       └── Runtime.h                         launches core 1, runs the loops
│   └── src/core/*.cpp, src/pico/*.cpp
├── firmware/                       ── YOUR BOARD ──
│   ├── board_pins.h                pin numbers
│   └── main.cpp                    builds drivers/switches/config, calls pico::run()
├── host/python/kiichigo/           ── HOST SIDE ──
│   ├── protocol.py                 mirror of Protocol.h + Framing
│   └── client.py                   Controller class
├── tests/                          native tests + kiichigo_sim
└── docs/
    ├── ARCHITECTURE.md             this file (generic library)
    └── hardware/                   kiichigo board: schematic PDF + board guide
```

### Dependency layers

Arrows point from "uses" to "used". **Nothing below a layer may include anything above it.**
This rule is what keeps the core portable.

```mermaid
flowchart TB
    FW["firmware/main.cpp<br/>(board)"]
    PICO["kiichigo/pico/*<br/>TB67S128FTG, MCP23S17, Inputs,<br/>UsbCdcStream, Runtime"]
    LINK["core/HostLink"]
    CORE["core/MotionCore"]
    UTIL["core/Framing, Protocol,<br/>SpscQueue, Types, Config, Platform"]
    HAL["hal/StepperDriver, DigitalInput, ByteStream<br/>(pure interfaces)"]
    SDK[("Pico SDK")]

    FW --> PICO
    FW --> LINK
    FW --> CORE
    PICO --> HAL
    PICO --> LINK
    PICO --> CORE
    PICO --> SDK
    LINK --> CORE
    LINK --> UTIL
    LINK --> HAL
    CORE --> UTIL
    CORE --> HAL
    UTIL --> HAL
```

`core/` and `hal/` must **never** include `pico/...` or SDK headers. The native test build
would catch it, because it has no SDK.

### CMake targets

| Target | Contains | Used by |
|---|---|---|
| `kiichigo_motion_core` | `src/core/*.cpp`, include path | tests, sim, and indirectly everything |
| `kiichigo_motion` | core + `src/pico/*.cpp`, links `pico_stdlib`, `pico_multicore`, `hardware_spi`, `hardware_gpio`; defines `KIICHIGO_PLATFORM_PICO=1` | firmware |

Both are `INTERFACE` libraries (the Pico SDK convention). Their sources are compiled as
part of the consuming executable, with its flags. That is why `KIICHIGO_PLATFORM_PICO` and
`PICO_STDIO_USB_STDOUT_TIMEOUT_US` also reach the SDK's own sources.

---

## 3. Execution contexts and who owns what

This is the single most important section for avoiding bugs. Code runs in **three contexts**:

```mermaid
flowchart LR
    subgraph C0["CORE 0 · thread · HostLink::poll()"]
        RX["decode frames"]
        TX["send ACK / EVENT / STATUS"]
    end
    subgraph C1L["CORE 1 · thread · servo_update() every 1 ms"]
        SV["commands, switches, playback,<br/>homing, velocity shaping"]
    end
    subgraph C1I["CORE 1 · interrupt · step_tick() every 25 µs"]
        ST["DDA, STEP/DIR pins"]
    end

    RX -- "setpoints_ (SPSC, 64)" --> SV
    RX -- "commands_ (SPSC, 16)" --> SV
    SV -- "events_ (SPSC, 32)" --> TX
    SV -- "status_ (seqlock)" --> TX
    SV -- "step_[i].rate (atomic)" --> ST
    ST -- "step_[i].count (atomic)" --> SV
```

The step interrupt **preempts** the servo loop on core 1. They share a core but not the same
moment in time: the servo can be interrupted between any two instructions.

### Ownership table

"Owner" means the only context allowed to **write** it.

| Data (in `MotionCore`) | Owner (writer) | Readers | How it's shared safely |
|---|---|---|---|
| `step_[i].rate` | servo | step ISR | `std::atomic<int32_t>`, a single 32-bit store/load |
| `step_[i].count`, `step_[i].phase`, `step_[i].dir` | step ISR | servo (`position()`) | atomic 32-bit values, read together with a retry loop (§7) |
| `step_[i].pulse/dir_valid` | step ISR | nobody else | private to the ISR |
| `js_[i]` (offset, v_cmd, hold, homed, switches, phase) | servo | servo | single context |
| `state_`, `alarm_`, `enabled_`, playback fields | servo | servo | single context |
| `setpoints_` queue | core 0 pushes | servo pops / peeks / clears | SPSC; see §10.3 |
| `commands_` queue | core 0 pushes | servo pops | SPSC |
| `events_` queue | servo pushes | core 0 pops | SPSC |
| `status_` + `status_seq_` | servo (`publish_status`) | core 0 (`read_status`) | seqlock; see §10.4 |
| `stream_period_us_` | servo (`SetStreamPeriod`) | servo, core 0 (INFO) | atomic |
| `config_`, `joints_[]` | constructor only | everyone | immutable after `begin()` |

**The rule:** if you add a field, decide its owner and put it in this table. If two contexts
must write it, redesign: route the change through a command (core 0 → core 1) or an event
(core 1 → core 0).

### Which `MotionCore` methods may be called from where

| Method | Context |
|---|---|
| `begin()` | once, before the runtime starts |
| `step_tick()` | **only** the step interrupt |
| `servo_update()` | **only** the core 1 servo loop |
| `push_setpoint`, `push_command`, `pop_event`, `read_status`, `stream_period_us`, `setpoint_queue_level`, `joint_count`, `joint`, `config` | core 0 (host side) |

Calling a servo-side method from core 0 is a data race, even if it seems to work.

---

## 4. Startup sequence

```mermaid
sequenceDiagram
    autonumber
    participant M as main() (core 0)
    participant HW as drivers / MCP / inputs
    participant MC as MotionCore
    participant RT as pico::run()
    participant C1 as core 1

    M->>M: stdio_init_all(), init_fan(), init_spi()
    M->>HW: construct TB67S128FTG x3 (pins out, STBY low = standby)
    M->>HW: construct MCP23S17, Mcp23s17Input x3 (SPI: IODIR, GPPU, IPOL)
    M->>MC: MotionCore(cfg, joints, 3), copies the config
    M->>MC: begin()
    MC->>MC: validate config (returns error string or nullptr)
    MC->>HW: set_enabled(false) on every driver
    MC->>MC: state = Disabled, publish_status()
    M->>RT: run(core, link)
    RT->>C1: multicore_launch_core1(core1_main)
    C1->>C1: alarm_pool_create_with_unused_hardware_alarm()
    C1->>C1: add repeating timer: step_tick every 25 µs
    loop forever (core 1)
        C1->>MC: servo_update(t) every 1 ms
    end
    loop forever (core 0)
        RT->>RT: link.poll(time_us_64())
    end
```

Points worth knowing:

- **Hardware objects are function-`static`** inside `main()`. Core 1 uses them forever, so they
  must never be destroyed. They are not globals, because a global's constructor would run
  before the SDK runtime has initialised the hardware.
- **The firmware boots Disabled.** The TB67S128FTG constructor puts STBY low *before* anything
  else, so motors are de-energised from the first microsecond.
- If `begin()` fails, the firmware never starts the runtime and blinks the fan.
- The firmware **does not wait** for a USB connection. The motion core runs regardless.

---

## 5. The life of a setpoint and a command

### A setpoint

```mermaid
sequenceDiagram
    autonumber
    participant Py as Python Controller
    participant USB as USB CDC
    participant HL as HostLink (core 0)
    participant Q as setpoints_ queue
    participant SV as servo (core 1, 1 kHz)
    participant ISR as step ISR (core 1, 40 kHz)
    participant D as driver pins

    Py->>USB: frame(SETPOINT seq, f32 x n)
    USB->>HL: bytes
    HL->>HL: FrameDecoder: COBS + CRC ok
    HL->>HL: length == 3 + 4n? all finite?
    HL->>Q: push_setpoint() (full: EVENT QUEUE_OVERFLOW)
    Note over Q: waits here, prefill gives ~30 ms latency
    SV->>Q: pop at each segment boundary (every 10 ms)
    SV->>SV: interpolate -> p_des, v_ff
    SV->>SV: tracking + clamps -> v_cmd
    SV->>ISR: step_[i].rate = v_cmd x steps_per_unit x tick x 2^32
    loop every 25 µs
        ISR->>ISR: phase += |rate|, overflow?
        ISR->>D: STEP high (one tick), count +/- 1
    end
    SV-->>HL: status_ (positions from count)
    HL-->>Py: STATUS every 20 ms
```

There is **no ACK per setpoint**: at 100 Hz that would double the traffic. The host learns
what happened from `STATUS.last_seq` (newest setpoint consumed) and `STATUS.queue_level`,
and from EVENTs if something goes wrong.

### A command (e.g. ENABLE)

```mermaid
sequenceDiagram
    autonumber
    participant Py as Python
    participant HL as HostLink (core 0)
    participant SV as servo (core 1)

    Py->>HL: frame(ENABLE 1)
    HL->>HL: parse into Command{type, arg}
    HL->>SV: push_command() (full: ACK QUEUE_FULL now)
    Note over SV: next servo cycle (<= 1 ms)
    SV->>SV: handle_command(): state checks, act
    SV->>HL: events_.push(Ack{ENABLE, OK})
    SV->>SV: ... rest of the cycle ..., publish_status()
    HL->>Py: ACK(ENABLE, OK)
    HL->>Py: STATUS (may still predate the command!)
    HL->>Py: STATUS (guaranteed to reflect it)
```

**Why commands execute on core 1, not core 0:** state checks such as "HOME is only allowed
when Idle" must be atomic with the state change. If core 0 checked the state and core 1
changed it a microsecond later, the check would be stale. Executing everything on the
state's owner makes this race impossible.

**Why the Python client waits for two STATUS frames after an ACK:** the servo pushes the ACK
in the *middle* of its cycle and publishes the status at the *end*. Core 0 might send the ACK
and then read a status snapshot from before the command. The second STATUS frame after the
ACK is always newer. (`Controller._command` does this.)

### Keeping pace: how the host and the Pico stay in sync

**The host and the Pico never synchronise their clocks, and there is no handshake per
setpoint.** The Pico's own clock sets the pace. Between them sits a buffer, and the only job
of the host is to keep that buffer from running dry or overflowing.

Think of a water tank: the host pours setpoints in at the top whenever it gets to them. The
Pico drains exactly one out of the bottom every 10.000 ms, timed by its own crystal. The
STATUS frames work like a level gauge the host watches.

```mermaid
flowchart LR
    H["Host (Python)<br/>sends about every 10 ms"]
    BUF["Setpoint buffer<br/>(64 slots, first in first out)<br/>─────────<br/>#44 newest<br/>#43<br/>#42 next out"]
    P["Pico playback<br/>takes one every 10 ms<br/>(its own clock)"]
    H -- "SETPOINT frames<br/>(seq + positions)" --> BUF
    BUF --> P
    P -. "STATUS every 20 ms:<br/>queue_level, last_seq" .-> H
```

Here is what it looks like over time. The host's sends are irregular (USB delivers in bursts,
and an OS can pause a process for a few ms). The Pico takes setpoints out at exact 10 ms
intervals no matter what:

```
time (ms)   0    10   20   30   40   50   60   70   80   90   100
            |----|----|----|----|----|----|----|----|----|----|
host sends  #0   #1  #2    #3   #4  #5     #6  #7   #8  #9
Pico takes            #0   #1   #2   #3   #4   #5   #6   #7   #8
waiting     1    1    2    1    2    2    1    2    2    2    1
```

- #1 → #2 were sent 8 ms apart, #5 → #6 14 ms apart. The Pico still takes each one exactly
  10 ms after the previous, so **sending jitter never reaches the motors**.
- Playback starts once `stream_prefill` (3) setpoints are queued, here at 19 ms, so it
  begins at the next servo cycle (20 ms). The Pico takes a setpoint out at the *start* of the
  10 ms segment that moves toward it, so the joint arrives at #0's position at 30 ms. That
  ~30 ms is the price of the buffer: the delay between the host choosing a position and the
  motor reaching it.

How each part works:

| Question | Answer | Details |
|---|---|---|
| How does the Pico know which setpoint is which? | By **order**, not by time. Each setpoint carries a sequence number (`seq`) and the buffer is first-in-first-out. Setpoint #42 isn't tied to a particular Pico loop, only to its place in line. | §10.3 (the queue), §5 "A setpoint" |
| Who decides when the next one is used? | **The Pico.** `run_playback()` takes the next setpoint every time 10 ms of *its own* time has passed. | §8 "Segments" |
| How does the host know what was played? | Every STATUS frame carries `last_seq` (the newest setpoint taken out) and `queue_level` (how many are waiting). There is no per-setpoint ACK. | §5 "A setpoint", §10.2 |
| What stops the buffer from slowly draining or overflowing? | The PC's clock and the Pico's crystal never tick at exactly the same rate (tens of ppm apart). `Controller.stream()` nudges its sending pace by 0.5 % per setpoint above or below a target level of `prefill + 1`, so over a long stream the level settles around 4. | §12 "`stream()`" |
| What if setpoints stop arriving? | Buffer empty → hold the last position (`STREAM_UNDERRUN`). Still empty after 100 ms → brake to a stop (`WATCHDOG_STOP`). | §8 "Underrun, watchdog, drain" |
| Does STOP have to wait in the buffer? | **No.** Commands (STOP, ESTOP, HOME, …) travel in a separate command queue, and the Pico acts on them within 1 ms. Only setpoints are delayed by the buffer. | §5 "A command" |

To change the trade-off: a larger `stream_prefill` tolerates a less punctual host but adds
latency (prefill × stream period). A shorter stream period (`set_stream_period()`) lowers
latency but needs a host that can keep up. See §14 "Change timing constants" and "Tuning".

---

## 6. The step generator (DDA)

`MotionCore::step_tick()` runs every `step_period_us` (25 µs, i.e. 40 kHz) in an interrupt on
core 1. It is **integer-only**: no floats, no division, no logging. The RP2040 has no FPU,
and the code must finish well inside 25 µs for all joints.

### The idea: a phase accumulator

Each joint has a 32-bit unsigned accumulator `phase`. Every tick, the joint's *rate* is added to
it. When it **wraps past 2³²**, that's one step. So the step frequency is exactly
proportional to the rate. The accumulator starts at **half a step** (2³¹), so the first step
fires after half a step of commanded travel (see "Sub-step position" below):

```
steps per tick = |rate| / 2^32
```

Picture a wheel with 2³² positions turning by `rate` each tick; one step per full revolution.

```
phase   ▲ 2^32 ┤        /|        /|        /|
        │      │      /  |      /  |      /  |
        │      │    /    |    /    |    /    |
        │      │  /      |  /      |  /      |
        │    0 ┼/────────┴/────────┴/────────┴──▶ ticks
STEP    │      ┌┐        ┌┐        ┌┐
        │   ───┘└────────┘└────────┘└──────────
                 ^ wrap = step (pin high for exactly one tick)
```

### From velocity to rate (done in the servo, `write_rate`)

```
steps_per_tick = v_cmd [units/s] x steps_per_unit [steps/unit] x step_period_us x 1e-6 [s]
rate           = steps_per_tick x 2^32        (signed; sign = direction)
```

**Worked example, x axis at 120 mm/s** (1/16 microstepping):
`steps_per_unit` = 200 × 16 / 72 = 44.44 steps/mm, so 5333 steps/s.
steps_per_tick = 5333 × 25e-6 = 0.1333, rate = 0.1333 × 2³² ≈ 572,662,306.
The phase wraps every 7.5 ticks on average, so steps come alternately 7 and 8 ticks apart
(175 / 200 µs). The fractional part carries over in the accumulator, so the *average* rate is
exact even though individual intervals are quantised to ticks (this quantisation is the timing
jitter, at most 25 µs).

### Sub-step position

The accumulator also tells us **how far the joint has got toward its next step**. The servo
uses that, so it sees a smooth position instead of one that jumps a whole step at a time:

```
sub-step fraction = (phase - 2^31) / 2^32        in [-0.5, +0.5), sign flipped when moving backwards
position          = (count + offset + fraction) / steps_per_unit
```

```
commanded position   ───────────────────────────────▶  (smooth, what the servo sees)
                          |         |         |
steps fire at         n+0.5     n+1.5     n+2.5        (the half-step boundaries)
physical step         n    │ n+1     │ n+2     │ n+3   (= commanded position rounded)
```

Because the phase starts at half a step, a step fires exactly when the commanded position
crosses a half-step boundary. **The motor's physical step is always the commanded position
rounded to the nearest step**, and the reported position is never more than half a step from it.

On a **direction change** the ISR sets `phase = -phase` (two's complement). That mirrors the
progress around the current step, so the sub-step position is continuous through a reversal,
and the next step in the new direction again fires at a half-step boundary. (An earlier version
reset the phase instead; the half-step jump this caused showed up as acceleration spikes at
every reversal.)

### The per-tick algorithm

```mermaid
flowchart TD
    A([tick, for each joint]) --> B{pulse high<br/>from last tick?}
    B -- yes --> C[step_low<br/>pulse = false]
    B -- no --> D
    C --> D{rate == 0?}
    D -- yes --> Z([next joint])
    D -- no --> E{direction differs<br/>from DIR pin?}
    E -- yes --> F[set_direction, phase = -phase<br/>skip stepping this tick<br/>= DIR setup time]
    F --> Z
    E -- no --> G["phase += |rate|"]
    G --> H{wrapped?}
    H -- no --> Z
    H -- yes --> I[step_high, pulse = true<br/>count += +/-1]
    I --> Z
```

### Timing guarantees (and why they hold)

```
tick:      0     1     2     3     4     5     6
DIR   ─────┐                 (direction change)
           └───────────────────────────────────
STEP  ___________╱╲_____╱╲__________________
           ^     ^     ^
           |     |     step 2 (needs >= 2 ticks after step 1)
           |     step 1: first tick after DIR changed
           DIR set; no step allowed this tick
```

- **Pulse width = exactly one tick (25 µs).** High on one tick, low on the next. The
  TB67S128FTG needs far less, so there is plenty of margin.
- **DIR setup time ≥ one tick.** After changing DIR the code `continue`s, so the earliest
  step comes on the next tick.
- **A step can't be missed during the low tick.** The accumulator still advances on the tick
  that lowers the pin. Could it wrap on that tick too? `begin()` guarantees
  `|steps_per_tick| ≤ 0.5`, i.e. `|rate| ≤ 2³¹`. After a wrap, `phase < |rate|`, so after
  one more add `phase < 2·|rate| ≤ 2³²`: **no wrap is possible on two consecutive ticks**.
  A direction change can leave the mirrored phase close to 2³², so the first step in the new
  direction may come on the very next tick. That's fine: the DIR-change tick itself had no
  step, and after that wrap the argument above applies again.
  The pin is never asked to go high on the tick it goes low.
- **Maximum step rate** = one step per two ticks = 1 / (2 × 25 µs) = **20 kHz per joint**.
  `begin()` rejects a `max_velocity` that would need more.

### Why one generator for all joints

All joints step on the same tick grid, from the same clock. Their relative timing can't
drift, and a joint never has to "catch up" with another. The old design (one repeating
timer plus one one-shot alarm per step per motor) had independent timers and could run out
of alarm slots.

### Why it's in RAM

`step_tick`, the timer callback and the drivers' `step_high/step_low/set_direction` carry
`KIICHIGO_HOT` / `__not_in_flash_func`, so they're linked into SRAM (addresses `0x2000xxxx`;
check with `arm-none-eabi-nm`). Code in flash runs through a cache shared by both cores, and
a cache miss caused by core 0's USB code could stretch a tick.

---

## 7. The servo loop

`MotionCore::servo_update(now_us)` runs every 1 ms on core 1. In one paragraph: **it decides,
for every joint, the velocity to command for the next millisecond**, and turns that into the
`rate` the step ISR uses.

### Order of operations

```mermaid
flowchart TD
    S([servo_update]) --> CMD["1. drain commands_ -> handle_command()<br/>(state changes, ACKs)"]
    CMD --> DROP["1b. not Idle/Running?<br/>discard setpoints (report once)"]
    DROP --> SW["2. update_switches()<br/>(read + debounce)"]
    SW --> POS["3. p_act[i] = position(i)<br/>(steps + sub-step fraction)"]
    POS --> ST{"4. per state:<br/>choose mode + target"}
    ST -- "Disabled / Alarm" --> HALT["Halt all"]
    ST -- Idle --> IDLE["Track(hold)<br/>try_start_stream()"]
    ST -- Running --> RUN["run_playback()<br/>Track(interpolated, v_ff)"]
    ST -- Stopping --> STOP["Velocity(0)"]
    ST -- Homing --> HOME["run_homing()<br/>per-joint phase machine"]
    HALT --> SHAPE
    IDLE --> SHAPE
    RUN --> SHAPE
    STOP --> SHAPE
    HOME --> SHAPE
    SHAPE["5. per joint: velocity shaping<br/>(tracking, clamps, switches, accel)"] --> RATE["6. write_rate(i) for all joints"]
    RATE --> DONE{"7. Stopping and<br/>all v_cmd == 0?"}
    DONE -- yes --> IDL["enter_idle()<br/>EVENT STOPPED"]
    DONE -- no --> PUB
    IDL --> PUB["8. publish_status()"]
```

### The three joint modes

Step 4 assigns every joint one of three modes:

| Mode | Input | Used by |
|---|---|---|
| **Track** | target position `p_des` + feed-forward velocity `v_ff` | Idle (hold), Running (stream), homing MoveOff, joints not being homed |
| **Velocity** | target velocity `v_tgt` | Stopping (0), homing seek / back-off / locate / decelerate |
| **Halt** | none: `v_cmd = 0` immediately | Disabled, Alarm |

### Step 5 in detail: the velocity-shaping pipeline

Every joint in Track or Velocity mode passes through this chain. **The order matters**, and
each stage exists for a reason:

```mermaid
flowchart LR
    A["Track:<br/>v = v_ff + corr(e)<br/>Velocity:<br/>v = v_tgt"] --> B["clamp<br/>+/- max_velocity"]
    B --> C["soft-limit braking<br/>(if homed)"]
    C --> D{"moving into a<br/>pressed switch?"}
    D -- "yes, Running /<br/>Stopping / homing" --> AL["enter_alarm()<br/>LIMIT_SWITCH"]
    D -- "yes, Idle" --> BL["v_cmd = 0<br/>(blocked)"]
    D -- no --> E["acceleration limit:<br/>v_cmd += clamp(v - v_cmd, +/-a*dt)"]
    E --> F["v_cmd"]
```

#### (a) The tracking law (Track mode)

```
e    = p_des - p_act                              position error (units; p_act includes the sub-step fraction)
corr = sign(e) x min( Kp x |e| , sqrt(2 x 0.8 x a_max x |e|) )
v    = v_ff + corr

settle: if v_ff == 0 and |e| < 0.5 step and |v|, |v_cmd| < 1 step/s:   v = v_cmd = 0
```

- **`v_ff` (feed-forward)** is the slope of the current stream segment. When tracking well,
  this term does almost all the work, and the error stays near zero.
- **`Kp x |e|`** is a proportional correction (`position_gain`, default 50/s): an error of 1 mm
  adds 50 mm/s. It dominates for small errors.
- **`sqrt(2 x 0.8 x a_max x |e|)`** is the speed from which you can brake to a stop in exactly
  `|e|` using 80 % of max acceleration (from v² = 2·a·d). It dominates for big errors and
  prevents overshoot: a pure P-controller with an acceleration limit would overshoot and
  oscillate on large moves. The 20 % margin absorbs the 1 ms discretisation.
- The crossover is at `|e| = 1.6 a_max / Kp²`. For x (a = 300) that's 0.19 mm.
- **Why `p_act` includes the sub-step fraction.** With whole steps only, every step changes
  `e` by a full step, and `Kp x e` jumps with it: 3.75 mm/s per step on x at quarter-stepping.
  The acceleration limit turned those jumps into full-acceleration bursts, about every 10 ms
  during acceleration and deceleration. That was the source of the "grinding" motor noise in
  0.2.0. With the fraction, `e` changes smoothly.
- **Settle rule.** Holding a fixed target (no feed-forward), the correction decays
  exponentially toward zero and would never quite reach it. Once the joint is within half a
  step and slower than 1 step/s, the velocity is set to exactly zero. That's a negligible
  velocity jump, and it lets "at rest" mean `v_cmd == 0`, which homing, STOP and the Python
  client rely on. The motor then sits on the step nearest the target (see §6). Being measured
  smoothly, the joint can't hunt between two steps, so the old 0.6-step deadband is gone.

```
corr (units/s)
   ▲            Kp·|e|   ╱
   │                    ╱   ← P line (steep)
   │                   ╱
   │               ___╱________  sqrt(1.6·a·|e|)   ← braking curve (flatter)
   │          __--  ╱
   │      _--      ╱
   │   _-    min() = the lower of the two
   │ _/
   └────────────────────────────▶ |e|
```

#### (b) Soft-limit braking

When a joint is homed and `soft_limits` is on:

```
moving +:  v <= sqrt(2 x a_max x max(max_position - p_act, 0))
moving -:  v >= -sqrt(2 x a_max x max(p_act - min_position, 0))
```

This is the fastest speed from which the joint can still stop *at* the limit. Setpoints are
also clamped into the limits (§8), so this is a second, physical layer of protection: it
works even in Velocity mode (e.g. Stopping).

#### (c) Switch check

`into_min = min_switch exists && min_on && (v < 0 || v_cmd < 0)`, and the same for max.

- It checks both the *new* velocity `v` and the *current* `v_cmd`, so a joint still coasting
  into a switch is caught even if the new target points away.
- During homing, the joint's **own homing switch** is ignored here (`ignore_min/ignore_max`),
  because the homing sequence deliberately drives into it.
- Outcome by state: **Running, Stopping or homing this joint → alarm** (everything halts).
  **Idle, or a joint not being homed → just blocked** (`v_cmd = 0`). This lets you rest on a
  switch, or start a stream that moves away from it.

#### (d) Acceleration limit

```
v_cmd += clamp(v - v_cmd, -a_max x dt, +a_max x dt)        dt = servo period
```

This is the last stage, so **no path can produce a velocity jump** (except Halt/alarm,
which deliberately stop dead). This one line is why the controller is safe against any
setpoint the host sends.

### Positions: `count + offset + fraction`

```
p_act = (step_[i].count + js_[i].offset_steps + sub-step fraction) / steps_per_unit      (position())
```

- `count` is the raw step counter, and the fraction comes from `phase` and `dir` (§6). Only
  the ISR changes them. The step interrupt can fire *while* the servo reads them, so
  `position()` reads count, dir and phase, then re-reads count and dir and retries if either
  changed. A step or direction change in the middle of the read can't produce a position that
  is off by a step.
- `offset_steps` is owned by the servo. **Setting a position** (homing, `SET_POSITION`)
  only changes the offset, choosing the whole-step value that puts `position()` within half
  a step of the requested value. The ISR's state is never touched, so there is no race with
  the interrupt.
- STATUS reports this same `position()`, so the host and the servo always agree. The motor is
  physically on the nearest whole step.
- A negative `steps_per_unit` inverts the joint everywhere automatically: positive units →
  negative rate → DIR low.

### The `homed` flag

| Set by | Cleared by |
|---|---|
| homing completes for that joint | `HOME` starts on that joint |
| `SET_POSITION` | disabling (if `clear_homed_on_disable`) |
| | an alarm while the joint was moving (abrupt stop may lose steps) |
| | `STOP` or alarm during homing |

Soft limits and `requires_homing` both depend on it.

---

## 8. Stream playback

### Segments

Setpoints arrive every `stream_period` (T = 10 ms). The servo runs 10× faster, so between
the previous setpoint (`seg_from_`) and the next one (`seg_to_`) it follows a **monotone cubic
Hermite curve**, using `seg_t_` (time into the segment). Position *and velocity* are
continuous from one segment to the next:

```
position                                            ● = setpoints (every T = 10 ms)
   ▲                                  ●             ─ = p_des, evaluated every 1 ms
   │                          _.-‾‾‾‾
   │                 ●  _.-‾‾‾                      velocity at each setpoint (the tangents u)
   │          _.-‾‾‾‾                               is chosen from the slopes on either side,
   │   ●_.-‾‾‾                                      so there are no corners
   └───┼─────────┼─────────┼─────────┼──▶ time
       │  seg A  │  seg B  │  seg C  │
```

The curve between two setpoints is defined by their positions and a **velocity (tangent) at
each end**. `begin_segment()` fixes both when the segment starts:

- **Start velocity** = the previous segment's end velocity. This guarantees continuity.
- **End velocity** = from the slopes either side of the new setpoint: `slope_in` (this
  segment) and `slope_out` (toward the *next* queued setpoint, peeked from the buffer, which
  prefill normally keeps non-empty). It uses Fritsch–Carlson limiting: zero at a peak or
  valley, or next to a flat segment; otherwise the average slope, capped at 3× the smaller one.
  If no next setpoint is queued, the end velocity is 0 (plan to arrive at rest).

Two properties matter:

- **No corners → no acceleration chatter.** Linear interpolation (0.2.0) made the feed-forward
  velocity a staircase that changed every 10 ms. Combined with whole-step feedback (§7), that
  produced the 100 Hz bang-bang acceleration heard as grinding.
- **Monotone → never overshoots a setpoint.** A plain spline (Catmull-Rom) was tried first. It
  swung slightly *backwards* when starting from rest, which drove a joint resting on a limit
  switch into it and raised an alarm (caught by `limit_switch_alarm_and_escape`). Fritsch–Carlson
  tangents keep the curve between neighbouring setpoints.

Tangents are fixed when a segment starts, so a setpoint arriving mid-segment can't bend the
curve being played.

`run_playback()` each servo cycle:

1. `seg_t_ += dt`.
2. **While** `seg_t_ >= T`: pop the next setpoint. If there is one, `begin_segment()` shifts
   the segment (`from = to`, `to = new`, `seg_t_ -= T`) and computes the end tangent, and
   `last_seq_` is updated. If the buffer is empty, see underrun below.
3. Evaluate the Hermite curve at `t = seg_t_ / T`: `p_des = from + h01·Δ + h10·u_from·T + h11·u_to·T`,
   and `v_ff` is its derivative.

The `while` (not `if`) lets playback catch up if more than one boundary passed in one cycle.

### Starting a stream (`try_start_stream`, in Idle)

```mermaid
flowchart TD
    A([Idle, servo cycle]) --> B{setpoints_ empty?}
    B -- yes --> Z([stay Idle])
    B -- no --> C["start prefill timer (first time)"]
    C --> D{"size >= prefill<br/>OR draining<br/>OR waited prefill x T?"}
    D -- no --> Z
    D -- yes --> E{"every requires_homing<br/>joint homed?"}
    E -- no --> R1["flush, EVENT<br/>SETPOINT_REJECTED(NOT_HOMED)"]
    E -- yes --> F{"first setpoint within<br/>max_start_error of p_act?<br/>(after soft-limit clamp)"}
    F -- no --> R2["flush, EVENT<br/>SETPOINT_REJECTED(START_TOO_FAR)"]
    F -- yes --> G["seg_to = hold position<br/>seg_t = T (pop immediately)<br/>state = Running<br/>EVENT STREAM_STARTED"]
    G --> H["run_playback() in the same cycle"]
```

- **Prefill** (default 3) buffers 30 ms before moving. USB delivers frames in bursts and a
  desktop OS can stall a process for several ms, so the buffer absorbs that jitter. The
  measured end-to-end latency in the tests is ~29 ms.
- **The "waited prefill × T" escape** means a host that sends only one or two setpoints
  still gets them played.
- The **first segment** runs from the current hold position to the first setpoint, so there is
  no jump.

### Underrun, watchdog, drain

```mermaid
stateDiagram-v2
    direction LR
    [*] --> Playing
    Playing --> Underrun: boundary reached,<br/>buffer empty,<br/>not draining
    Underrun --> Playing: setpoint arrives
    Underrun --> Stopping: empty for<br/>watchdog_timeout<br/>(EVENT WATCHDOG_STOP)
    Playing --> Idle: boundary reached,<br/>buffer empty,<br/>draining<br/>(EVENT STOPPED)
    Stopping --> Idle: all v_cmd == 0<br/>(EVENT STOPPED)
```

- **Underrun:** hold the last setpoint (`seg_from = seg_to`, tangents and `v_ff` = 0), raise
  `EVENT STREAM_UNDERRUN` once, set STATUS flag bit 0. The tracking law brings the joint to
  rest at the last target, under the acceleration limit.
- **Watchdog:** `underrun_us_` accumulates while starved; at `watchdog_timeout_us` (100 ms)
  the controller enters Stopping, i.e. a controlled deceleration at max acceleration. This
  is what stops the robot when the cable is pulled.
- **Drain** (`STOP` with drain = 1): sets `draining_`. When the buffer runs dry at a segment
  boundary, the stream *ends cleanly*: hold = the last setpoint, state = Idle. Because Idle
  tracks `hold`, the joint settles exactly on the final setpoint.
- **STOP without drain:** `enter_stopping()` flushes the queue and decelerates where it is.

### Soft limits on setpoints (`sanitize`)

Each popped setpoint is clamped into `[min_position, max_position]` for homed joints with
soft limits. The first clamp in a stream raises `EVENT SOFT_LIMIT_CLAMPED` (reported once,
reset at stream start, so it can't flood the link).

---

## 9. State machine, limits and homing

### Controller states

```mermaid
stateDiagram-v2
    [*] --> Disabled: begin()
    Disabled --> Idle: ENABLE 1
    Idle --> Disabled: ENABLE 0
    Idle --> Running: setpoints ready<br/>(prefill, homed, start error ok)
    Idle --> Homing: HOME
    Running --> Idle: drain finished
    Running --> Stopping: STOP 0 / watchdog
    Homing --> Idle: all joints homed
    Homing --> Stopping: STOP
    Stopping --> Idle: every v_cmd == 0
    Idle --> Alarm: ESTOP
    Running --> Alarm: ESTOP / limit switch
    Homing --> Alarm: ESTOP / limit switch /<br/>switch not found
    Stopping --> Alarm: ESTOP / limit switch
    Disabled --> Alarm: ESTOP
    Alarm --> Idle: CLEAR_ALARM (enabled)
    Alarm --> Disabled: CLEAR_ALARM (not enabled)
```

Transitions happen in exactly three kinds of places, all on core 1:

- `handle_command()`: host commands.
- The state-specific logic in `servo_update()` (`try_start_stream`, `run_playback`,
  `run_homing`, the Stopping completion check).
- `enter_alarm()`: called from velocity shaping (limit switch), `home_fail()`, and the ESTOP command.

Helper transitions (`enter_idle`, `enter_stopping`, `enter_alarm`) do the bookkeeping so
callers can't forget it. **Always use them instead of assigning `state_` directly.**

| Helper | Does |
|---|---|
| `enter_idle()` | `hold = p_act` for all joints, reset homing phases, drain/prefill flags → Idle |
| `enter_stopping()` | flush setpoints, clear drain/underrun, un-home joints that were mid-homing → Stopping |
| `enter_alarm(code, joint)` | un-home moving joints, `v_cmd = 0` and rate 0 **immediately**, flush, → Alarm, EVENT ALARM_RAISED. No-op if already in Alarm (the first cause is kept). |

### Which command is accepted where

| Command | Disabled | Idle | Homing | Running | Stopping | Alarm |
|---|---|---|---|---|---|---|
| ENABLE 1 | → Idle | ok | ok | ok | ok | drivers on, stays Alarm |
| ENABLE 0 | ok | → Disabled | BAD_STATE | BAD_STATE | BAD_STATE | drivers off, stays Alarm |
| HOME | BAD_STATE | → Homing | BAD_STATE | BAD_STATE | BAD_STATE | BAD_STATE |
| SET_POSITION | ok | ok | BAD_STATE | BAD_STATE | BAD_STATE | BAD_STATE |
| STOP 0 | ok | flush queue | → Stopping | → Stopping | ok | ok |
| STOP 1 (drain) | ok | start pending points now | → Stopping | finish queue → Idle | ok | ok |
| ESTOP | → Alarm | → Alarm | → Alarm | → Alarm | → Alarm | ok |
| CLEAR_ALARM | ok | ok | ok | ok | ok | → Idle / Disabled |
| SET_STREAM_PERIOD | ok | ok | BAD_STATE | BAD_STATE | BAD_STATE | BAD_STATE |
| SETPOINT | dropped | queued | dropped | queued | dropped | dropped |

("dropped": in every state except Idle and Running, the servo discards queued setpoints
each cycle and sends **one** `EVENT SETPOINT_REJECTED(BAD_STATE)` per episode. That
way, points sent during homing or a stop can never start a stale stream later.)

### Limit switches

`update_switches()` reads every switch once per servo cycle and debounces with a counter:

```
raw:      0 0 1 0 1 1 1 1 1 0 1 1 ...     (sampled every 1 ms)
counter:  0 0 1 0 1 2 3→flip             switch_debounce = 3
state:    0 0 0 0 0 0 1 1 1 1 1 1         (needs 3 consecutive disagreeing samples)
```

A glitch shorter than `switch_debounce` ms is ignored. Worst-case detection delay is
`switch_debounce` ms plus one cycle (about 4 ms). At 100 mm/s that's 0.4 mm of travel before
the alarm, plus the switch's own mechanical over-travel. Keep `max_velocity` in mind
when you mount switches.

How a pressed switch is treated is explained in §7 (c).

### Homing sequence (per joint, `run_homing`)

Every joint in the HOME mask runs its own copy of this phase machine at the same time.
Joints not being homed hold their position (Track mode).

```mermaid
stateDiagram-v2
    [*] --> SeekFast
    SeekFast --> DecelFast: switch pressed
    SeekFast --> FAIL: travelled > max_travel
    DecelFast --> BackOff: v_cmd == 0
    BackOff --> BackOffClear: switch released
    BackOff --> FAIL: travelled > max_travel
    BackOffClear --> DecelBack: moved `backoff` past release
    DecelBack --> Locate: v_cmd == 0
    Locate --> MoveOff: switch pressed<br/>-> set_position(home_position)
    Locate --> FAIL: travelled > backoff + max_travel
    MoveOff --> Done: at home_position - dir x backoff,<br/>v_cmd == 0
    Done --> [*]
    FAIL --> [*]: enter_alarm(HOMING_FAILED)
```

What the motion looks like (direction = −1, switch at the bottom):

```
position
   ▲
 start ●╲                                           fast seek  (seek_velocity)
   │     ╲
   │      ╲                       ╱‾‾‾‾‾●  rest = home + backoff   (MoveOff, Track mode)
   │       ╲     back off  ╱‾‾‾‾‾╲     ╱
   │        ╲      ╱‾‾‾‾‾‾╱       ╲   ╱
   │         ╲    ╱ (seek_velocity) ╲_╱  slow locate (locate_velocity)
 switch ┄┄┄┄┄┄╲__╱┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄┄●┄┄┄┄┄┄┄┄┄┄┄┄  trigger -> position := home_position
   └────────────────────────────────────────────▶ time
             overshoot (decel)
```

Why two touches: the fast seek finds the switch quickly but triggers late (debounce delay ×
speed). The slow second approach triggers almost exactly at the switch's actuation point,
which makes homing repeatable. The position is **latched at the slow trigger**, then the
joint moves off so it doesn't rest on the switch.

`phase_ref` stores where the current phase started, for the `max_travel` guards.

---

## 10. Communication: framing, HostLink, cross-core data

### 10.1 Frames on the wire

```
 ┌──────────── COBS-encoded ─────────────┐
 │ payload (id + body)   │ CRC16 lo │ hi │  0x00
 └───────────────────────────────────────┘  ^ frame delimiter
```

**COBS** (Consistent Overhead Byte Stuffing) rewrites the data so it contains **no zero
bytes**. 0x00 can then mark frame boundaries unambiguously. Each zero is replaced by a
"code" byte saying how far away the next zero is. The overhead is one byte per 254 bytes.

Real example, `ENABLE 1` (generated by the code):

```
payload        10 01                 (id 0x10, on = 1)
+ crc16 (LE)   10 01 5d 0e           (CRC = 0x0E5D)
COBS + 0x00    05 10 01 5d 0e 00     (05 = "4 non-zero bytes follow, then end of block")
```

A setpoint with zeros in it, `SETPOINT seq=5, [1.0, 0.0, -2.5]`:

```
payload  20 05 00 00 00 80 3f 00 00 00 00 00 00 20 c0      + crc  db 02
groups  [20 05] 0 [] 0 [] 0 [80 3f] 0 [] 0 [] 0 [] 0 [] 0 [] 0 [20 c0 db 02]
frame    03 20 05 01 01 03 80 3f 01 01 01 01 01 05 20 c0 db 02 00
         ^code    ^  ^  ^code       ^  ^  ^  ^  ^  ^code         ^delimiter
```

Why this design:

- **Resynchronisation.** If the receiver starts mid-stream or a byte is lost, it discards
  until the next 0x00 and is back in sync. Text protocols with newlines have the same
  property, but binary floats would contain newline bytes.
- **CRC-16** catches corrupted frames. The decoder drops them and HostLink answers
  `ACK(0, BAD_FRAME)`, so the host knows something was lost.
- **Fixed binary layouts** are compact (a 3-joint setpoint is 19 bytes on the wire) and need
  no parsing of numbers.

`FrameDecoder::push()` collects bytes until 0x00, then COBS-decodes and checks the CRC.
Frames longer than `kMaxEncodedFrame` are flagged and dropped at the next delimiter.

### 10.2 HostLink

`HostLink::poll(now)` runs in a tight loop on core 0:

```mermaid
flowchart TD
    A([poll]) --> B["read up to 512 bytes<br/>(budget keeps output flowing<br/>under input floods)"]
    B --> C{frame complete?}
    C -- valid --> D["handle_frame()"]
    C -- error --> E["ACK(0, BAD_FRAME)"]
    D --> F
    E --> F
    C -- no --> F["drain events_ -> ACK / EVENT frames"]
    F --> G{"now >= next_status?"}
    G -- yes --> H["read_status() (seqlock)<br/>send STATUS"]
    G -- no --> I([return])
    H --> I
```

`handle_frame()` handles PING and GET_INFO **directly on core 0**, since they don't touch
motion state. It validates SETPOINT (exact length, finite numbers) before queueing.
Everything else becomes a `Command` for core 1. A malformed command gets `ACK(BAD_ARGS)`
straight away and never reaches core 1.

Transmit buffers (`tx_payload_`, `tx_frame_`) are **members**, not stack arrays: core 0's
stack on the Pico is small, and the largest frame (INFO with 8 joints) is ~330 bytes.

STATUS layout (17-byte header + 8 bytes per joint):

```
offset 0   1..4      5      6      7..8   9..10     11     12      13      14       15       16   17..
       id  time_us   state  alarm  flags  last_seq  queue  enabl.  homed   min_sw   max_sw   n    [f32 pos, f32 vel] x n
```

### 10.3 The SPSC queue (`SpscQueue.h`)

A ring buffer with two counters that only ever increase (wrapping at 2³²):

```
            tail (consumer owns)       head (producer owns)
             │                          │
buf: [ . . . X X X X X X X . . . . . . ]      size = head - tail
              └── items waiting ──┘           index = counter & (N-1)   (N power of 2)
```

- **Only the producer writes `head`; only the consumer writes `tail`.** No location has two
  writers, so no compare-and-swap is needed. Plain atomic loads and stores are enough, which
  matters because the RP2040's Cortex-M0+ has no atomic read-modify-write instructions.
- **Memory ordering:** the producer writes the item *then* stores `head` with `release`. The
  consumer loads `head` with `acquire` *then* reads the item. This guarantees the consumer
  never sees the new `head` before the item's bytes. The same pairing applies in reverse for
  `tail` (so the producer never overwrites a slot still being read).
- `clear()` is consumer-only (`tail = head`). That's why "flush the setpoints" is always done
  on core 1, never by core 0.

### 10.4 The status seqlock

STATUS is ~90 bytes, too big to copy atomically. A **seqlock** lets core 1 publish it every
cycle without ever waiting for core 0:

```
writer (core 1, publish_status)          reader (core 0, read_status)
  seq = seq + 1   (odd: writing)           loop:
  fence(release)                             s1 = seq (acquire);  odd? retry
  write all fields                           copy struct
  fence(release)                             fence(acquire)
  seq = seq + 1   (even: done)               s2 = seq;  s1 != s2? retry
```

If core 1 publishes while core 0 is copying, the sequence numbers differ and core 0 simply
copies again. The writer never blocks, which is the property the real-time side needs.

---

## 11. Pico platform layer

### Drivers

| Class | Pins | `set_enabled(true)` | Notes |
|---|---|---|---|
| `TB67S128FTG` | DIR, STEP, STBY, MODE0..2 | STBY high | Microstep mode is set once in the constructor, while in standby. `microsteps(mode)` returns 1…128 for computing `steps_per_unit`. |
| `StepDirDriver` | STEP, DIR, optional EN | EN to its active level | Generic: A4988, DRV8825, TMC2209 (step/dir), DM542… `invert_dir` flips DIR. |

TB67S128FTG mode pins (same mapping as the 0.1 firmware): the binary mode index goes on
MODE2..MODE0. Full = 000, Half = 001, Quarter = 010, 1/8 = 011, **1/16 = 100** (used on this
board; it was Quarter in 0.2.0), 1/32 = 101, 1/64 = 110, 1/128 = 111.

### MCP23S17 and switch inputs

- SPI transaction = 3 bytes: opcode `0x40 | addr<<1 | R/W`, register, data. At 1 MHz, a
  read takes ~30 µs including overhead.
- `read_port_cached(port, max_age_us)`: the three switches are all on port A, so the first
  `read()` each servo cycle does one SPI read, and the other two reuse it (cache age 500 µs).
  That's one SPI transaction per millisecond instead of three.
- After the runtime starts, **the expander belongs to core 1**. Don't use it from core 0.
  The SDK's SPI functions are not safe to call from both cores at once.
- `Mcp23s17Input` with `pullup = true` enables the chip's 100 kΩ pull-up. The MCP23S17 has
  **no pull-downs**, so active-high switches need an external resistor.
- The INT pin (GPIO 20) is wired but unused. Polling at 1 kHz is simpler and has bounded latency.

`GpioInput` is the same thing for a switch on a Pico pin (`gpio_get` takes nanoseconds).

### UsbCdcStream

- `read_byte()`: `getchar_timeout_us(0)`, non-blocking.
- `write()`: `stdio_put_string(data, len, false, false)`, a **raw** write with no newline and no
  CR/LF translation, which is essential for binary data. If no host has the port open, data
  is dropped rather than blocking.
- `PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000` (set in the library's CMake) limits how long a
  write can block if the host stops reading. This only ever stalls core 0; motion is
  unaffected.

### Runtime (`Runtime.cpp`)

```
core1_main():
    pool = alarm_pool_create_with_unused_hardware_alarm(2)   <- created ON core 1,
                                                                so its IRQ fires on core 1
    add_repeating_timer(pool, -25 us, step_timer_cb)         <- negative = fixed period
                                                                between starts (no drift)
    next = now
    forever:
        next += servo_period
        busy-wait until next
        core.servo_update(next)
        if (now - next > servo_period):   overrun -> count it, next = now (resync)
```

- The servo loop **busy-waits** instead of sleeping. Core 1 has nothing else to do, and a
  busy wait has no scheduling jitter.
- `servo_update` receives the *scheduled* time `next`, not the actual time, so timestamps are
  evenly spaced.
- `servo_overruns()` counts cycles that started more than one period late. It should stay 0.
  If you add heavy work to the servo, check it (e.g. expose it in a debug message).
- **CPU budget** has not been measured on hardware yet. To measure it: toggle a spare GPIO at
  the start and end of `step_timer_cb` / `servo_update` and look at it with a scope or logic
  analyser. Expect the step ISR to take a few µs per tick for 3 joints.

---

## 12. Python host package

### Threads and queues inside `Controller`

```mermaid
flowchart LR
    subgraph user["your thread"]
        API["enable(), home(), stream(), ..."]
    end
    subgraph reader["reader thread (daemon)"]
        RL["_read_loop: serial.read -> FrameDecoder -> parse"]
    end
    API -- "_send(frame) (lock)" --> SER[("serial port")]
    SER --> RL
    RL -- STATUS --> ST["_status + Condition"]
    RL -- ACK --> AQ["_acks queue"]
    RL -- PONG/INFO --> PQ["_pongs / _infos"]
    RL -- EVENT --> EV["events queue (public)<br/>+ internal flags:<br/>_homing_done, _rejection, _alarm_event<br/>+ on_event callback"]
    ST --> API
    AQ --> API
    EV --> API
```

### Commands: `_command(payload)`

1. Discard stale ACKs for the same command id.
2. Send, then wait for an ACK with a matching id (ignoring `ACK(0, BAD_FRAME)` from earlier
   garbage).
3. Non-OK → `CommandError`.
4. **Wait for two fresh STATUS frames** (see §5) so `ctl.status` reflects the command.

### `stream(trajectory, duration)`

```
period = info.stream_period_us
t_next = now
for k in 0 .. duration/period:
    sleep until t_next                    <- absolute schedule: errors don't accumulate
    send_setpoint(trajectory(k x period))
    trim   = clamp(0.005 x (queue_level - (prefill + 1)), +/-5 %)
    t_next += period x (1 + trim)          <- send slower if the buffer is filling, faster if draining
    raise if an alarm or rejection event arrived
stop(drain=True)
wait_stream_done()
```

**Why the trim:** the host's clock and the Pico's crystal differ by tens of ppm. Over a long
stream, a host that is 0.01 % fast gains one setpoint every 100 s and would eventually
overflow the 64-slot buffer (or drain it, if slow). The trim keeps the buffer level near
`prefill + 1`.

`wait_stream_done()` returns only when **all** of these hold: state Idle, `queue_level == 0`,
`last_seq` equals the last sequence number sent, and every velocity is exactly 0. Each
condition closes a specific race:
- Idle alone isn't enough (could be the status from *before* the stream started).
- `last_seq` alone isn't enough (the joint may still be decelerating onto the final point).

### `move_to(target, duration=None)`

A **minimum-jerk** profile `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵` from the current position to the target.
It starts and ends with zero velocity and zero acceleration, which is gentle on mechanics.
If no duration is given, it picks the shortest one that keeps every joint under
`speed_fraction` (default 50 %) of its limits, using the profile's peaks:
`v_peak = 1.875·d/T` and `a_peak = 5.77·d/T²`.

### `protocol.py`

A line-for-line mirror of `Protocol.h`, `Types.h` (enums) and `Framing.cpp`. `parse()` turns a
payload into an `Info`, `Status`, `Ack`, `Event` or `("pong", token)`. The C++ ↔ Python frame
cross-check test (§13) is what keeps the two in sync. It already caught one offset bug
during development.

---

## 13. Tests and the simulator

### Native C++ tests (`tests/test_main.cpp` + `tests/sim.h`)

The trick that makes them possible: `MotionCore` only talks to hardware through the `hal/`
interfaces, so the tests plug in fakes:

- **`SimDriver`** keeps a *physical* step position and **checks timing on every edge**:
  rising edge while already high, a step on the same tick as a DIR change, DIR changed during
  a pulse, minimum gap between steps. Any violation increments `timing_errors`.
- **`SimSwitch`** is pressed when the driver's *physical* position is past a threshold, like a
  real switch on the machine.
- **`Sim::run_us()`** calls `step_tick()` every simulated tick and `servo_update()` every
  servo period, exactly as the Pico would, but in zero wall-clock time. An optional callback
  plays the host (pushing setpoints at the stream rate).

| Test | Proves |
|---|---|
| `crc_known_vector`, `frame_*`, `spsc_queue_wraps` | framing and queue correctness |
| `disabled_until_enabled` | boots safe; ENABLE energises |
| `stream_tracks_trajectory_within_limits` | tracking error < 1 step after latency; v/a limits never exceeded; zero timing errors |
| `drain_stop_settles_exactly_on_last_setpoint` | clean stream end |
| `watchdog_decelerates_when_stream_stops` | host-silence safety |
| `start_too_far_rejected`, `requires_homing_blocks_stream_until_set_position` | stream start checks |
| `soft_limits_clamp_and_brake` | clamping and braking stop at the limit |
| `limit_switch_alarm_and_escape` | alarm on hit, blocked into the switch, free to move away |
| `homing_sequence_finds_switch`, `homing_fails_without_switch_hit` | homing accuracy and the failure guard |
| `estop_halts_immediately_and_unhomes_moving_joints`, `disable_rejected_while_moving` | e-stop and state rules |
| `setpoints_dropped_outside_idle_and_running` | points sent during homing are discarded and reported once |
| `homing_on_inverted_axis` | homing with a negative `steps_per_unit` |
| `acceleration_is_smooth_on_short_and_long_moves`, `motion_is_smooth_through_direction_reversals` | commanded acceleration follows the trajectory (no 100 Hz chatter); these fail on 0.2.0 |
| `stream_never_overshoots_between_setpoints` | monotone interpolation stays within the setpoints |
| `config_validation` | `begin()` rejects impossible configs |
| `hostlink_*` | protocol dispatch, error replies, INFO fits with 8 joints |
| `write_reference_frames` | dumps real frames for the Python cross-check |

### `kiichigo_sim` (`tests/sim_server.cpp`)

The same `MotionCore` + `HostLink`, running in **real time** on a Linux/macOS pseudo-terminal
(it prints the `/dev/pts/N` path). It advances simulated time to match the wall clock,
1 ms at a time. It's used by the Python end-to-end tests and is the best way to develop host
code without hardware. Add `-v` to print state changes.

### Python tests (`host/python/tests/`)

- `test_protocol.py`: framing round trips, layouts, plus **decoding frames produced by the C++
  code** (`KIICHIGO_FRAMES=...`).
- `test_sim_e2e.py`: launches `kiichigo_sim` and drives it with the real `Controller`: info,
  homing, moves, a streamed circle, soft limits, e-stop, watchdog.

**Run everything before every commit:**

```bash
cmake -S tests -B build-tests && cmake --build build-tests && ./build-tests/kiichigo_tests
KIICHIGO_FRAMES_OUT=/tmp/f.bin ./build-tests/kiichigo_tests >/dev/null
KIICHIGO_FRAMES=/tmp/f.bin KIICHIGO_SIM=build-tests/kiichigo_sim python3 -m pytest host/python/tests
cmake -S . -B build && cmake --build build          # firmware still compiles
```

---

## 14. Maintainer's cookbook

### Add a new host command (e.g. `SET_MAX_VELOCITY`)

1. **`core/Protocol.h`**: add an id in `msg::` (host→controller range `0x01–0x7F`).
2. **`core/HostLink.cpp` → `handle_frame()`**: parse the body into a `Command`
   (`mask`, `arg`, `values[]`). Validate length and ranges here, and answer `BAD_ARGS` early.
3. **`core/MotionCore.cpp` → `handle_command()`**: add a `case`. Check the state, act, and
   **always** `ack(c.type, result)` exactly once.
4. If it adds state, record the owner in the table in §3.
5. **`host/python/kiichigo/protocol.py`**: add to `Msg` and a builder function.
6. **`client.py`**: add a method that calls `self._command(...)`.
7. **Tests**: a C++ test in `test_main.cpp` (state rules + effect) and, if useful, an e2e test.
8. **Docs**: README protocol table, the command table in §9 here, and an entry in `CHANGES.md`.
9. Bump `kProtocolVersion` **and** `PROTOCOL_VERSION` if old hosts would misbehave.

### Add a new event

`Types.h` `EventCode` → raise it with `notify(EventCode::X, joint, value)` on core 1 →
`protocol.py` `EventCode` (and `Event.describe()` if `value` needs decoding) → README table.

### Support a new driver chip

Subclass `kiichigo::StepperDriver` in `include/kiichigo/pico/` + `src/pico/`, and add the
file to `lib/kiichigo_motion/CMakeLists.txt`. Make `step_high/step_low/set_direction` a
single `gpio_put` each and mark them `KIICHIGO_HOT`. Configure microstepping in the
constructor. Start in the disabled state. Use `TB67S128FTG.cpp` as the template.

If the chip needs a minimum pulse width longer than one tick (25 µs), or a DIR setup time
longer than one tick, the step generator must change. That's unlikely for modern drivers.

### Add a new switch source or transport

- Switch: implement `DigitalInput::read()` returning "pressed". It runs at 1 kHz on core 1;
  keep it under ~50 µs.
- Transport (UART, TCP…): implement `ByteStream` (non-blocking `read_byte`, a `write` that
  drops rather than blocks forever) and pass it to `HostLink`. Nothing else changes.

### Add a per-joint config field

`Config.h` (with a comment and default) → validate in `MotionCore::begin()` → use it on the
servo side → optionally report it in INFO (`HostLink::send_info` **and** `protocol.py` `parse`;
that's a protocol change) → README config table.

### Change timing constants

| Constant | Constraint |
|---|---|
| `step_period_us` | ≥ 5; ISR work for all joints must fit with margin. Max step rate = 1/(2 × period). |
| `servo_period_us` | ≥ `step_period_us`; the servo work must finish within it (watch `servo_overruns()`). |
| `stream_period_us` | ≥ `servo_period_us`. Interpolation quality improves with more servo cycles per segment. |
| `stream_prefill` | ≥ 1, < 64. Latency = prefill × stream period. |

`begin()` enforces these.

### Tuning

- **Following lags or wanders:** raise `position_gain` (e.g. 80). Too high plus a low
  `max_acceleration` makes it buzz at standstill.
- **Frequent `STREAM_UNDERRUN`:** raise `stream_prefill`, or lower the stream rate.
- **Motor stalls on fast moves:** lower `max_acceleration` first, then `max_velocity`.

### Releasing a version

Set the version in `project(kiichigoMotion VERSION ...)` in the top `CMakeLists.txt` and in
`host/python/kiichigo/__init__.py`, add a `## x.y.z` section to `CHANGES.md`, then push a
`vX.Y.Z` tag: GitHub Actions tests, builds every board and publishes the release. The full
guide, including which number to bump, is [RELEASING.md](https://github.com/mohas95/kiichigoMotion/blob/main/RELEASING.md).

### Document an API change

The API pages on the documentation site are generated from the code on every build, so the
code comments are the documentation:

- **C++:** a `///` comment above a public class, function, field or enum value (or `///<`
  after it on the same line). Use `@param name ...` and `@return ...` for functions. Plain
  `//` comments stay internal. `docs/api/gen_cpp.py` runs Doxygen on
  `lib/kiichigo_motion/include/` and lays out the pages; it lists which headers go on which
  page, so add a new header there.
- **Python:** a Google-style docstring (`Args:`, `Returns:`, `Raises:`) on public classes,
  methods and functions in `host/python/kiichigo/`. Names starting with `_` are not shown.

Preview with `mkdocs serve` (needs `doxygen` installed for the C++ pages).

---

## 15. Invariants and gotchas

Breaking any of these causes bugs that tests may not catch. Re-read before changing core code.

1. **No `printf`/`puts` in firmware using `UsbCdcStream`.** Text corrupts the binary stream.
   For debugging, add an EVENT, or temporarily enable UART stdio on spare pins.
2. **Every object core 1 touches lives forever** (`static`). A stack object passed to
   `MotionCore` = use-after-free on core 1.
3. **`step_tick()` is integer-only and tiny.** No floats (RP2040 has no FPU), no division, no
   calls that may block, no flash-resident callees.
4. **One writer per variable** (§3). Cross-core changes go through `commands_` / `events_`.
5. **Only the consumer clears a queue.** Never call `setpoints_.clear()` from core 0.
6. **State changes go through `enter_idle/enter_stopping/enter_alarm`** where one exists.
7. **Every command gets exactly one ACK.** The Python client waits for it.
8. **`core/` and `hal/` never include SDK or `pico/` headers.** The native tests enforce this.
9. **`Protocol.h` ↔ `protocol.py` change together**, with the cross-check test run, and a
   version bump if incompatible.
10. **The acceleration clamp is the last stage of velocity shaping.** Don't add a stage after
    it that can change `v_cmd`, except deliberate hard stops (alarm / switch block).
11. **`|steps_per_tick| ≤ 0.5`** must hold for every joint (validated in `begin()`). The DDA's
    "no wrap on consecutive ticks" guarantee depends on it.
12. **Joint masks are 8 bits.** `kMaxJoints` can't exceed 8 without widening the protocol.
13. **Payload ≤ `kMaxPayload` (400).** INFO is the largest message; if you add per-joint INFO
    fields, recheck the size (`hostlink_info_fits_with_eight_long_named_joints`).
14. **Soft limits must sit inside the switches**, or clamped motion will trigger the switch.
15. **Position changes only via `set_position()` (offset)**, never by writing `count`.
16. **The servo reads step state only through `position()`.** Its retry loop is what makes
    reading count, dir and phase safe against the step interrupt.
17. **Keep the interpolation monotone.** Any new interpolation scheme must not swing past
    setpoints; `stream_never_overshoots_between_setpoints` and the limit-switch tests check this.

---

## 16. Glossary

| Term | Meaning |
|---|---|
| **Joint units** | The unit you chose for a joint (mm, deg, ...). Everything except `steps_per_unit` is in these. |
| **Setpoint** | One absolute target position for every joint, streamed every `stream_period`. |
| **Segment** | The interval between two consecutive setpoints; interpolated with a monotone cubic. |
| **Sub-step fraction** | How far the DDA has progressed toward the next step; makes the measured position smooth. |
| **Prefill** | Setpoints buffered before playback starts (jitter absorber). |
| **Underrun** | Buffer empty at a segment boundary; the controller holds the last target. |
| **Watchdog** | Stops motion if underrun lasts `watchdog_timeout_us`. |
| **Drain** | `STOP(1)`: finish queued setpoints, then rest on the last one. |
| **DDA** | Digital Differential Analyzer: the phase-accumulator step generator. |
| **Tick** | One step-generator interrupt (25 µs). |
| **Servo cycle** | One `servo_update` (1 ms). |
| **Feed-forward (`v_ff`)** | The velocity implied by the stream itself; the controller adds a small correction to it. |
| **Hold** | The target a joint tracks while Idle (or not homing). |
| **SPSC** | Single-producer / single-consumer lock-free queue. |
| **Seqlock** | Writer-never-waits scheme for publishing the status snapshot. |
| **COBS** | Byte stuffing that removes zeros so 0x00 can delimit frames. |
| **ISR** | Interrupt service routine (here: the step tick). |
| **Homed** | The joint's position is known (homed or `SET_POSITION`). Required for soft limits. |
