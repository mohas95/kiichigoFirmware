# kiichigo Motion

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

> **Documentation site:** <https://mohas95.github.io/kiichigoMotion/>
>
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
3. [Documentation](#documentation)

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

### 1. Flash the firmware

Download the `.uf2` for your Pico from the
[latest release](https://github.com/mohas95/kiichigoMotion/releases/latest):

| Board | File |
|---|---|
| Raspberry Pi Pico 2 W (the kiichigo board's default) | `kiichigoMotion-<version>-pico2_w.uf2` |
| Raspberry Pi Pico 2 | `kiichigoMotion-<version>-pico2.uf2` |
| Raspberry Pi Pico W | `kiichigoMotion-<version>-pico_w.uf2` |
| Raspberry Pi Pico | `kiichigoMotion-<version>-pico.uf2` |

Hold BOOTSEL, plug in the Pico and copy the file onto the drive that appears. It boots
**Disabled**: drivers in standby, nothing moves until the host says so. `picotool info <file>`
shows a file's version.

**Or build it yourself** with the Pico SDK toolchain (the Raspberry Pi Pico VS Code extension
installs everything):

```bash
git clone https://github.com/mohas95/kiichigoMotion.git
cd kiichigoMotion
cmake -S . -B build            # board defaults to pico2_w; -DPICO_BOARD=pico | pico_w | pico2
cmake --build build -j
```

The result is `build/firmware/kiichigoFirmware.uf2`. Without the VS Code extension or
`PICO_SDK_PATH`, CMake downloads Pico SDK 2.1.1, the release the official builds use. Use one
build folder per board (`-B build-pico`): CMake remembers a folder's board.

### 2. Install the Python package

Use the same version as the firmware: the wheel attached to the same release,

```bash
pip install https://github.com/mohas95/kiichigoMotion/releases/download/v<version>/kiichigo-<version>-py3-none-any.whl
```

or, from a checkout, `pip install -e host/python`. `kiichigo.__version__` shows the installed
version.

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

> **Before homing real hardware**, work through the
> [first power-up checklist](https://mohas95.github.io/kiichigoMotion/latest/getting-started/first-power-up/):
> check directions, travel lengths and the drive train in `firmware/main.cpp` against your machine.

## Documentation

**Full documentation: <https://mohas95.github.io/kiichigoMotion/>**

| Topic | Page |
|---|---|
| First power-up checklist (verify units, directions, limits) | [Getting started](https://mohas95.github.io/kiichigoMotion/latest/getting-started/first-power-up/) |
| How steppers, drivers, microstepping and streaming work | [Concepts](https://mohas95.github.io/kiichigoMotion/latest/concepts/) |
| Python host API | [Python host](https://mohas95.github.io/kiichigoMotion/latest/guides/python-host/) |
| Using the library in your own firmware | [Using the library](https://mohas95.github.io/kiichigoMotion/latest/guides/library/) |
| Raising speed and acceleration | [Tuning](https://mohas95.github.io/kiichigoMotion/latest/guides/tuning/) |
| Full API reference (Python `Controller`, C++ classes) | [API](https://mohas95.github.io/kiichigoMotion/latest/api/) |
| Configuration fields, wire protocol | [Configuration](https://mohas95.github.io/kiichigoMotion/latest/reference/configuration/), [Protocol](https://mohas95.github.io/kiichigoMotion/latest/reference/protocol/) |
| Tests and the simulator | [Simulator and tests](https://mohas95.github.io/kiichigoMotion/latest/getting-started/testing/) |
| Limitations and roadmap | [Roadmap](https://mohas95.github.io/kiichigoMotion/latest/roadmap/) |
| Versions, releasing, the build workflow (maintainers) | [RELEASING.md](RELEASING.md) |

The same pages are in [`docs/`](docs/) as Markdown. The site is versioned: its address opens
the latest release's docs, a menu in the header switches to older releases or to `dev`
(`main`, unreleased changes). GitHub Actions publish it; see
[RELEASING.md](RELEASING.md#documentation-site). To preview it locally:

```bash
pip install -r docs/requirements.txt
mkdocs serve                       # http://127.0.0.1:8000
```

The API pages are generated from the code: install [Doxygen](https://www.doxygen.nl) too for
the C++ ones (`apt install doxygen` / `brew install doxygen`).

## License

See `LICENSE`.
