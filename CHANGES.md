# Changes

Newest first. Each entry says **what** changed and **why**, so the history stays readable
without digging through commits. Versions follow [semantic versioning](https://semver.org/);
see [RELEASING.md](https://github.com/mohas95/kiichigoMotion/blob/main/RELEASING.md). A release's `## x.y.z` section becomes its GitHub release notes.

---

## 2.0.0 (unreleased)

First release of the setpoint-streaming rewrite. It replaces the text-command firmware tagged
`v1.0.0`. **Not compatible with 1.0.0**: the host protocol, the units (millimetres instead of
motor revolutions) and the host software all changed. Use this firmware with the `kiichigo`
Python package from the same release, or with HORTIS' motion plugin.

- **Setpoint streaming:** the host streams absolute joint positions at 100 Hz; the Pico
  interpolates them into smooth step pulses and handles limits, homing, soft limits and a
  host watchdog on its own (details under 0.2.0 below).
- **Smooth, quiet motion:** monotone cubic interpolation, sub-step position tracking and 1/16
  microstepping remove the grinding during acceleration.
- **Correct distances:** x/y use the real 72 mm/rev pulleys and z the 8 mm-lead screw;
  positions recorded in mm with earlier builds need converting (below).
- **Release files:** firmware for the Raspberry Pi Pico, Pico W, Pico 2 and Pico 2 W, and the
  Python package as a wheel, attached to every release.
- **Documentation:** <https://mohas95.github.io/kiichigoMotion/>.

### Releases and versioning
- One version for the whole project, set in `project(kiichigoMotion VERSION x.y.z ...)` in the
  top `CMakeLists.txt`. The firmware's `.uf2` carries it (`picotool info`); the Python package
  (`kiichigo.__version__`, which `pyproject.toml` reads) must match. This release is 2.0.0
  because the original firmware is tagged `v1.0.0` and the protocol is incompatible with it.
- New GitHub Actions workflow `.github/workflows/release.yml`: every push and pull request runs
  the native and Python tests and builds the firmware for `pico`, `pico_w`, `pico2` and
  `pico2_w` with a pinned Pico SDK (2.1.1). Pushing a tag `vX.Y.Z` also publishes a GitHub
  release with the `.uf2` / `.elf` files per board, the Python wheel, `SHA256SUMS` and this
  file's section as the notes. It stops if the tag, CMake and Python versions disagree.
- New maintainer guide `RELEASING.md` (also on the documentation site); README and the quick
  start explain installing from a release.
- **Versioned documentation site**, published with mike: a version menu in the header, `latest`
  (the newest release, which the site's address opens), one `X.Y` folder per release, and
  `dev (unreleased)` for `main`. `docs.yml` builds every pull request with `--strict` and
  publishes `dev`; `release.yml` publishes `X.Y` after each release. Its first run clears the
  unversioned copy the old `gh-deploy` workflow left on `gh-pages`. Links into the site now go
  through `latest/`.

### Fixed: drive-train constants (x/y and z distances were wrong)
- `firmware/main.cpp` now uses the machine's real drive train, from its parts list:
  **x, y: GT2 belt on 36-tooth pulleys = 72 mm/rev** (was 60: an assumed 20-tooth, 3 mm-pitch
  belt) and **z: T8 lead screw, 2 mm pitch × 4 starts = 8 mm lead** (was 2: the pitch had been
  taken for the lead). These match `mm_per_rev` in the old chip-interface config (72, 72, 8).
  Both values came from `PosePlanner.h`, which was never compiled into the original firmware,
  and were marked ASSUMED in 0.2.0.
- Effect of the old values: x/y moves and speeds were 20 % larger than commanded, z moves and
  speeds 4 × larger (a 5 mm/s z limit ran at 20 mm/s, homing seeked z at 8 mm/s). Homing still
  worked because it relies only on the switches. **Re-check positions you recorded in mm before
  this change:** x/y values must be multiplied by 1.2 and z values by 4 to reach the same
  physical spot.
- New steps per mm at 1/16: x/y 44.44 (was 53.33), z 400 (was 1600). Firmware speed ceilings
  rise to x/y 450 mm/s and z 50 mm/s.
- The simulator (`tests/sim_server.cpp`) uses the same values.
- Speed limits raised to what the machine already ran at before the fix (the old constants
  had made it move faster than configured): x/y `max_velocity` 100 → **120 mm/s**,
  `max_acceleration` 300 → **360 mm/s²**; z `max_velocity` 5 → **20 mm/s**,
  `max_acceleration` 25 → **100 mm/s²**, homing seek 2 → **8 mm/s**, locate 0.5 → **1 mm/s**.
  x/y homing (20 / 2 mm/s) is unchanged.
- Docs: new "Drive train" section in `docs/hardware/kiichigo_board.md` (mechanism per axis,
  steps per mm, resolution, speed ceilings, pitch vs lead); derived numbers updated in the
  first power-up checklist, tuning guide, concepts pages, ARCHITECTURE.md and `Config.h`.

### Documentation
- **Documentation site** (<https://mohas95.github.io/kiichigoMotion/>), built with MkDocs
  Material from `mkdocs.yml` + `docs/`. `.github/workflows/docs.yml` rebuilds it and publishes
  it to the `gh-pages` branch on every push to `main` that touches the docs; this replaces the
  earlier Jekyll placeholder on that branch. New pages: getting started, a Concepts section
  (stepper motors and drivers, microstepping and torque, what limits speed, step generation
  and PIO, motion control and streaming, states/limits/homing), guides (Python host, using the
  library, tuning speed and acceleration), configuration and protocol reference, roadmap, and
  the changelog. ARCHITECTURE.md and the board reference are published as they are.
- **API reference** on the site, generated from the code on every build: the Python package
  from its docstrings (mkdocstrings), the C++ library from its headers (Doxygen XML turned into
  pages by `docs/api/gen_cpp.py`). Public header comments converted from `//` to Doxygen `///`
  and completed (parameters, return values, every public field and enum value); Python
  docstrings written for every public class and function. Comments and docstrings only: the
  compiled code is unchanged. ARCHITECTURE.md §14 explains how to document an API change.
- README shortened to an overview and quick start; the detailed usage sections moved to the
  site (and `docs/`), so there is one copy of each.
- ARCHITECTURE.md: fixed the intro's pointer to the cookbook and invariants (sections 14 and 15).
- Renamed `changes.md` → `CHANGES.md` (conventional name, sorts next to README).
- Added `docs/ARCHITECTURE.md`: maintainer's guide with diagrams covering execution contexts
  and data ownership, startup, message flows, the DDA step generator, the servo pipeline,
  stream playback, the state machine, homing, framing, the Pico layer, the Python client,
  tests, a cookbook for common changes, and the invariants to preserve.
- README links to both.
- `docs/ARCHITECTURE.md` §5: new subsection "Keeping pace: how the host and the Pico stay in
  sync" (buffer diagram, send-vs-play timeline, and a question/answer table linking to the
  detailed sections).
- Added `docs/hardware/`: the kiichigo motherboard rev 2.0 schematic
  (`kiichigo_motherboard_rev2.0_schematic.pdf`) and `kiichigo_board.md`, which traces the
  signal chain for this implementation (host → Pico GPIO → drivers → motor and switch
  connectors), with the full pin map, the driver breakout-header map (J1–J4), the spare I/O
  on J5, and a checklist for board revisions. Verified the firmware pinout against the
  schematic: all pins match. Documented that driver U3 (M4) runs in parallel with M3 (x).

### Fixed: motor noise during acceleration and deceleration
- **Symptom:** motors loud, "grinding", while speeding up and slowing down, quiet at steady
  speed. **Cause (firmware):** the commanded acceleration chattered between full positive,
  zero and full negative acceleration about every 10 ms (100 Hz) instead of following the
  trajectory. Two flaws combined:
  1. setpoints were interpolated linearly, so the feed-forward velocity was a staircase that
     changed every 10 ms;
  2. the servo measured position in whole steps, so each step made the position correction
     jump (3.75 mm/s per step on x at 1/4 microstepping).
  The acceleration limit turned both into full-acceleration bursts. Measured in the simulator
  on a 10 mm jog: ripple 198 mm/s² rms with ±300 peaks, for a trajectory needing a smooth ≤ 150.
- **Fix:**
  - `MotionCore` now interpolates setpoints with a **monotone cubic Hermite** curve (tangents
    fixed per segment, Fritsch–Carlson limited). Velocity is continuous and the curve never
    swings past a setpoint. A plain spline was tried first and rejected: it moved backwards
    at stream start, into a pressed limit switch.
  - The servo measures a **sub-step position** from the step generator's phase accumulator.
    The phase now starts at half a step, so physical steps fire at half-step boundaries
    (position rounded to the nearest step), and on a direction change the phase is mirrored
    (`phase = -phase`) instead of carried over, so the position stays continuous through
    reversals. The servo reads count, dir and phase with a retry loop that's safe against the
    step interrupt.
  - The 0.6-step position deadband is replaced by a settle rule: holding a fixed target, a
    joint within half a step and slower than 1 step/s is stopped exactly.
  - Result: 10 mm jog ripple 5.7 mm/s² rms with peak 151 (trajectory 150); 350 mm move
    0.9 rms (was 26); through direction reversals 7 rms (was 206).
- **Behaviour change:** STATUS positions now include the sub-step fraction (the position the
  servo controls). The motor is physically on the nearest whole step, never more than half a
  step away. `SET_POSITION` lands within half a step of the requested value.
- New tests: `acceleration_is_smooth_on_short_and_long_moves`,
  `motion_is_smooth_through_direction_reversals` (both fail on 0.2.0) and
  `stream_never_overshoots_between_setpoints`. 26 native tests in total.

### Changed
- **1/16 microstepping** on the kiichigo board (was 1/4): `kStepMode` in `firmware/main.cpp`.
  steps_per_unit is now 53.33 steps/mm on x/y and 1600 on z. Max step rates at the current
  limits: 5,333 steps/s (x/y) and 8,000 (z), within the 20 kHz budget. `kiichigo_sim` mirrors it.
- Board guide: new section "Driver settings that affect noise and smoothness" (decay mode,
  AGC, current limit, from Pololu's carrier documentation). Corrected the RESET note: Pololu
  documents RESET as low by default.
- README: the linear-move overshoot numbers in the roadmap were re-measured with the new code.
- **y and z motor directions inverted** (`kYDir = kZDir = -1` in `firmware/main.cpp`, applied
  as a negative `steps_per_unit`). On the machine, x homed toward its switch but y and z homed
  away from theirs. All three axes now have 0 at the switch and positive away from it. Added
  the native test `homing_on_inverted_axis`.

### Fixed
- **INFO could exceed the frame size limit** with 7–8 joints and long names, and was then
  silently never sent. `kMaxPayload` raised from 250 to 400 bytes (largest INFO is 325).
  HostLink transmit buffers are now members, not stack arrays (core 0's stack is small),
  and `encode_frame` no longer needs a temporary buffer. Python `FrameDecoder.MAX_FRAME`
  raised to match. Regression test: `hostlink_info_fits_with_eight_long_named_joints`.
- **Setpoints received during Homing or Stopping were kept**, and could start a stale stream
  once the controller returned to Idle. Every state other than Idle and Running now
  discards queued setpoints and reports `SETPOINT_REJECTED(BAD_STATE)` once per episode.
  Regression test: `setpoints_dropped_outside_idle_and_running`.

---

## 0.2.0: setpoint-streaming rewrite (2026-12-09, development milestone)

Merged to `main` from the `v0.2.0` branch but never tagged; first released as 2.0.0.

A ground-up restructure from a text-command dispatcher into a generic setpoint-streaming
motion library plus a board-specific firmware. **Not backwards compatible**: the serial
protocol, the units and the class names all changed.

### New layout

```
lib/kiichigo_motion/          generic library (new)
  include/kiichigo/core/      portable: MotionCore, HostLink, Framing, Protocol, Config, Types, SpscQueue
  include/kiichigo/hal/       interfaces: StepperDriver, DigitalInput, ByteStream
  include/kiichigo/pico/      Pico layer: TB67S128FTG, StepDirDriver, MCP23S17, Inputs, UsbCdcStream, Runtime
firmware/                     kiichigo board firmware: board_pins.h + main.cpp (new)
host/python/                  Python package `kiichigo` + examples + tests (new)
tests/                        native unit tests + real-time simulator (new)
```

### Removed

The old sources were replaced, not ported. **Delete these from the branch**
(`git rm -r include src test`):

| Old file | Replaced by |
|---|---|
| `include/MotionCoordinator.h`, `src/MotionCoordinator.cpp` | `MotionCore` (motion) + `HostLink` (protocol) |
| `include/StepperMotor.h`, `src/StepperMotor.cpp` | per-joint state in `MotionCore`; one shared DDA step generator |
| `include/StepperDriver.h`, `src/StepperDriver.cpp` (empty) | `kiichigo/hal/StepperDriver.h` |
| `include/TB67S128FTG.h`, `src/TB67S128FTG.cpp` | `kiichigo/pico/TB67S128FTG.h` |
| `include/MCP23S17.h`, `src/MCP23S17.cpp` | `kiichigo/pico/MCP23S17.h` |
| `include/LimitSwitch.h`, `src/LimitSwitch.cpp` | `DigitalInput` + `GpioInput` / `Mcp23s17Input`; debouncing and limit logic moved into `MotionCore` |
| `include/Log.h`, `src/Log.cpp` | removed: stdout now carries the binary protocol; diagnostics are EVENT frames |
| `include/PosePlanner.h`, `src/PosePlanner.cpp` | host-side planning now lives in Python (`Controller.move_to` / `stream`) |
| `*.depreciated`, `src/test.cpp` | removed (still in git history) |
| `test/serial_command.py`, `test/motor_commands.txt` | `host/python/` package and examples |

### Architecture

- **Dual core.** Core 1 runs only motion: a 40 kHz step interrupt plus a 1 kHz servo loop.
  Core 0 runs the host link. *Why:* USB/printf could previously stall limit-switch polling for
  an unbounded time.
- **One step generator for all joints** (per-joint DDA phase accumulator on a single timer),
  instead of one repeating timer and one alarm per step per motor. *Why:* joints are now
  synchronised by construction; the alarm-pool exhaustion failure mode is gone; the pulse
  width is a fixed tick.
- **Step-interrupt code placed in SRAM** (`KIICHIGO_HOT`). *Why:* no flash-cache jitter from
  the other core.
- **Lock-free SPSC queues and a seqlock status snapshot** between the cores. *Why:* no
  mutexes in the real-time path, and no heap allocation anywhere (the old command queue
  allocated per command and was unbounded).
- **Portable core.** `MotionCore`/`HostLink`/framing include no SDK headers. *Why:* they can be
  unit-tested on a PC and reused on other platforms.

### Motion behaviour

- Host streams **absolute joint positions** at a fixed rate (default 100 Hz), and the controller
  interpolates at 1 kHz with velocity feed-forward. Replaces relative `MOVE label,revs,rpm`.
- **Acceleration limiting** on every joint, always. Previously motors started at full speed.
- **Watchdog.** If the stream stops for 100 ms, the controller decelerates to a stop. New.
- **Explicit state machine**: DISABLED / IDLE / HOMING / RUNNING / STOPPING / ALARM.
  Boots DISABLED with drivers in standby (previously drivers were energised at boot).
- **Proper homing**: fast seek → back off → slow locate → move off, with a max-travel guard.
  Replaces "set position when a switch is hit and reverse".
- **Soft limits** with braking distance. New.
- Units are per joint and user-defined (kiichigo board: **mm**) instead of revolutions.

### Bugs from the 0.1 review that are now fixed

- **Limit switch could be ignored while pressed** (`hit_flag_` stayed set if the back-off didn't
  release the switch, so the next move drove straight into the hard stop). Now a pressed switch
  always blocks motion toward it, and moving into it while running raises an alarm.
- **`LOG_WARN` never printed** (log level ordering put WARN below OUTPUT). Every rejection is
  now reported to the host as an ACK result or an EVENT code.
- **No flow control** (unbounded `std::queue`, host streaming with zero delay). The setpoint
  buffer is fixed (64) with overflow events, and the host trims its send rate from the
  reported buffer level.
- **Unbounded limit-switch latency** (polled from a loop that also did USB printf; HIT handler
  busy-waited). Now polled at a fixed 1 kHz on core 1 and debounced over 3 ms.
- **Unchecked `add_alarm_in_us`** could leave STEP stuck high. Gone with the new step generator.
- **Position reset to zero by `STANDBY` or a step-mode change.** Positions now only change via
  homing or `SET_POSITION`; disabling clears the *homed* flag instead (configurable).
- **Possible int32 overflow / UB in `revolve()`**. Gone; velocities are clamped and validated
  against the step generator's maximum rate in `begin()`.
- **`read_serial_line()` static buffer grew without bound.** Replaced by a fixed-size COBS
  frame decoder that resyncs on errors.

### Protocol

- Binary frames: COBS + CRC-16, little-endian. Text commands (`MOVE`, `STOP`, `HIT`,
  `STANDBY`) are gone. See README "Protocol reference".
- Every command gets an ACK with a result code; asynchronous EVENTs report alarms, homing,
  stream start/underrun/watchdog, rejections and soft-limit clamping. STATUS at 50 Hz.
- `GET_INFO` describes the joints (names, limits, flags), so hosts need no hard-coded config.

### Board firmware (`firmware/`)

- Same pinout as 0.1: TB67S128FTG z(0–5), y(6–11), x(12–15, 26, 27); MCP23S17 on SPI0
  (16–19), switches on port A0/A1/A2; fan PWM on 22. 1/4 microstepping as before.
- **ASSUMED values to verify**: 60 mm/rev belts (x, y) and 2 mm/rev lead screw (z), taken from
  the old `PosePlanner.h`; switches at the min end; `max_travel`; speeds. See README
  "First power-up checklist".
- The firmware no longer waits for a USB connection before starting.
- Fan blinks if `MotionCore::begin()` rejects the configuration.

### Tooling

- `tests/`: 20 native tests with a tick-accurate driver and switch simulation (step timing,
  DIR setup time, tracking error, limits, homing, watchdog, e-stop, protocol). Tracking error
  on a smooth trajectory is under one step.
- `kiichigo_sim`: the real core on a virtual serial port, for host development without hardware.
- Python: protocol tests, a C++ ↔ Python frame cross-check, and end-to-end tests against the simulator.
- Verified to build without warnings for both `pico2_w` (RP2350) and `pico` (RP2040).

---

## 1.0.0: original firmware (2026-11-04, tag `v1.0.0`)

Earlier versions of this file called it 0.1.0.

Text-command `MotionCoordinator` with per-motor repeating timers, `LimitSwitch` with
hit flags, MCP23S17 driver, and a TB67S128FTG driver.
