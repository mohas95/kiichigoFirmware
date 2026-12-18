# kiichigo motherboard: hardware reference for this implementation

The library in `lib/kiichigo_motion/` is hardware-agnostic. **This document covers only the
kiichigo implementation**: how the firmware in `firmware/` meets this specific board, from the
host's USB cable down to the motor and switch connectors.

| | |
|---|---|
| **Schematic** | [`kiichigo_motherboard_rev2.0_schematic.pdf`](kiichigo_motherboard_rev2.0_schematic.pdf) |
| Revision | 2.0 (schematic dated 2023-08-16, drawn by moha7108, McGill University) |
| Controller | Raspberry Pi Pico 2 W (U2); the firmware builds with `PICO_BOARD=pico2_w` |
| Firmware files | `firmware/board_pins.h` (pins), `firmware/main.cpp` (objects, units, limits) |
| Drive train | x, y: GT2 belt on 36-tooth pulleys (72 mm/rev); z: T8 lead screw, 8 mm lead. See [§4](#4-drive-train) |

The pin-by-pin checks below were made against schematic rev 2.0 and firmware 0.2.0.

---

## 1. The signal pipeline

```mermaid
flowchart LR
    subgraph HOST["Host PC"]
        PY["kiichigo.Controller<br/>(Python)"]
    end
    subgraph PICO["Pico 2 W (U2)"]
        C0["core 0<br/>HostLink"]
        C1["core 1<br/>MotionCore<br/>step ISR + servo"]
        C0 <--> C1
    end
    subgraph DRV["TB67S128FTG carriers"]
        U1["U1 (M1)"]
        U6["U6 (M2)"]
        U8["U8 (M3)"]
        U3["U3 (M4)<br/>parallel to M3"]
    end
    subgraph MOT["Motor connectors"]
        H1(("H1 z"))
        H2(("H2 y"))
        H3(("H3 x"))
        H4(("H4 x, 2nd"))
    end
    subgraph SW["Limit switch connectors"]
        H7["H7 Z"]
        H6["H6 Y"]
        H5["H5 X"]
    end
    MCP["MCP23S17 (U7)<br/>GPA0..2"]
    FAN["Q1 MOSFET -> H9, H10 fans"]
    PSU["H8 24 V in -> +24V,<br/>U4 -> +5-12V"]

    PY -- "USB CDC<br/>binary frames" --> C0
    C1 -- "GPIO 0-5" --> U1
    C1 -- "GPIO 6-11" --> U6
    C1 -- "GPIO 12-15, 26, 27" --> U8
    C1 -- "same M3 nets" --> U3
    U1 --> H1
    U6 --> H2
    U8 --> H3
    U3 --> H4
    H5 --> MCP
    H6 --> MCP
    H7 --> MCP
    MCP -- "SPI0<br/>GPIO 16-19" --> C1
    C0 -. "GPIO 22 (PWM)" .-> FAN
    PSU -.-> DRV
    PSU -.-> FAN
```

### End-to-end, per joint

| Joint (firmware) | C++ objects in `main.cpp` | Pico GPIO: DIR, STEP, STBY, MODE0, MODE1, MODE2 | Nets | Driver | Motor connector | Limit switch → MCP pin → C++ object |
|---|---|---|---|---|---|---|
| **z** | `z_drv`, `joints[2]` | 0, 1, 2, 3, 4, 5 | `M1_*` | U1 | H1 | H7 "Z-Axis" → GPA2 → `z_min` |
| **y** | `y_drv`, `joints[1]` | 6, 7, 8, 9, 10, 11 | `M2_*` | U6 | H2 | H6 "Y-Axis" → GPA1 → `y_min` |
| **x** | `x_drv`, `joints[0]` | 12, 13, 14, 15, 26, 27 | `M3_*` | U8 **and U3** | H3 **and H4** | H5 "X-Axis" → GPA0 → `x_min` |

**Motor directions** (verified on the machine, 2026-12-10): x runs as wired; y and z are
inverted in firmware (`kYDir`, `kZDir` = −1 in `main.cpp`, i.e. negative `steps_per_unit`).
On every axis, 0 is at the limit switch and positive points away from it. If a motor or its
cable is ever swapped, re-check its direction and flip its `k?Dir` sign.

How a single step travels, for example on z:

1. The host streams setpoints. `HostLink` (core 0) queues them, and `MotionCore::servo_update`
   (core 1) turns them into a step rate.
2. `MotionCore::step_tick` (core 1 interrupt) calls `TB67S128FTG::step_high()` →
   `gpio_put(1, 1)` → net `M1_STEP` → U1 pin 9 (STEP/CLK).
3. U1 drives OUT_A±/OUT_B± → connector H1 → the z motor coils.

How a switch press travels, for example on z:

1. The switch on H7 closes pin 3 to pin 2 (GND) → MCP23S17 GPA2 reads low.
2. Every 1 ms, `Mcp23s17Input::read()` (core 1) → `MCP23S17::read_port_cached('A')` → one
   SPI0 transaction on GPIO 16–19 → bit 2 low → "pressed" (active-low).
3. `MotionCore` debounces it (3 ms), then blocks motion toward the switch, or raises a
   LIMIT_SWITCH alarm / runs the homing sequence.

> The schematic names motors M1–M4 but not their axes. The z/y/x assignment comes from the
> original firmware; the switch connectors are the only parts the schematic labels by axis.
> The direction check in the README's *First power-up checklist* confirms each pairing.

---

## 2. Pico pin map (U2)

| Pico pin | GPIO | Net | Firmware use (`board_pins.h`) |
|---|---|---|---|
| 1 | 0 | M1_DIR | `kZDriver.dir` |
| 2 | 1 | M1_STEP | `kZDriver.step` |
| 4 | 2 | M1_STANDBY | `kZDriver.stby` |
| 5 | 3 | M1_MODE0 | `kZDriver.mode0` |
| 6 | 4 | M1_MODE1 | `kZDriver.mode1` |
| 7 | 5 | M1_MODE2 | `kZDriver.mode2` |
| 9 | 6 | M2_DIR | `kYDriver.dir` |
| 10 | 7 | M2_STEP | `kYDriver.step` |
| 11 | 8 | M2_STANDBY | `kYDriver.stby` |
| 12 | 9 | M2_MODE0 | `kYDriver.mode0` |
| 14 | 10 | M2_MODE1 | `kYDriver.mode1` |
| 15 | 11 | M2_MODE2 | `kYDriver.mode2` |
| 16 | 12 | M3_DIR | `kXDriver.dir` |
| 17 | 13 | M3_STEP | `kXDriver.step` |
| 19 | 14 | M3_STANDBY | `kXDriver.stby` |
| 20 | 15 | M3_MODE0 | `kXDriver.mode0` |
| 31 | 26 | M3_MODE1 | `kXDriver.mode1` |
| 32 | 27 | M3_MODE2 | `kXDriver.mode2` |
| 21 | 16 | MPLX_MISO | `kSpiMiso` (SPI0 RX) |
| 22 | 17 | MPLX_CS | `kSpiCs` (driven as plain GPIO) |
| 24 | 18 | MPLX_SCK | `kSpiSck` (SPI0 SCK) |
| 25 | 19 | MPLX_MOSI | `kSpiMosi` (SPI0 TX) |
| 26 | 20 | MPLX_INT (MCP INTA) | `kMcpInt`: wired, not used (switches are polled) |
| 27 | 21 | MPLX_INTB (MCP INTB) | not used; left as an input |
| 29 | 22 | SIG (fan MOSFET gate) | `kFanPwm` |
| 34 | 28 | (not connected) | free |
| 36 | 3V3 OUT | +3V3 rail | powers MCP23S17, driver IOREF/ENABLE, header pin 1 |
| 39 | VSYS | VSYS | broken out to header pin 27 of J1–J4 |
| 40 | VBUS | (not connected) | |

GPIO 0 and 1 drive the z driver, so **UART stdio must stay disabled**
(`pico_enable_stdio_uart(... 0)` in `firmware/CMakeLists.txt`). The host link uses USB.

---

## 3. Board blocks

### 3.1 Stepper drivers: 4 × TB67S128FTG carriers (U1, U6, U8, U3)

| Carrier pin | Connection | Notes |
|---|---|---|
| MODE0..2 (5–7) | Pico GPIO | Microstep mode. The firmware sets **1/16** (`100`, `kStepMode` in `main.cpp`) once at boot, while in standby. It was 1/4 in firmware 0.2.0. |
| DIR (8), STEP (9) | Pico GPIO | Driven by the step interrupt. |
| STANDBY (10) | Pico GPIO | **The only on/off control.** Low = standby (de-energised), high = running. `TB67S128FTG::set_enabled()`. |
| ENABLE (11) | +3V3 (via the IOREF rail) | Permanently enabled in hardware. |
| IOREF (2) | +3V3 | 3.3 V logic. |
| VIN (32, 33) | +24V | Motor supply. |
| GND | GND | |
| everything else | breakout header J1–J4 | See §3.2. Not controlled by firmware. |

**U3 (M4) shares every control net with U8 (M3):** `M3_DIR`, `M3_STEP`, `M3_STANDBY`,
`M3_MODE0..2`. Both x motors step in lockstep from the same pins, and the firmware treats them
as one joint. Consequences:

- Both motors must move the carriage the same way. Since DIR is shared, reverse the second
  motor by **swapping one coil pair in the H4 cable**, not in software.
- There is one X switch for two motors, so homing cannot square the gantry. If one side skips
  steps, the skew persists until corrected mechanically.
- U3's breakout header is J4 (nets `M4_*`), so its current limit and other settings are
  configured independently of U8's. Keep them matched.

### 3.2 Driver configuration headers J1–J4 (2 × 15, 2.54 mm)

Each header breaks out one carrier's configuration pins. **Header pin *n* = net `Mx_n`.**
J1 ↔ U1, J2 ↔ U6, J3 ↔ U8, J4 ↔ U3.

| Header pin | Carrier pin | | Header pin | Carrier pin |
|---|---|---|---|---|
| 1 | **+3V3** (logic high source) | | 2 | VREF (4) |
| 3 | RESET (12) | | 4 | MO (13) |
| 5 | LO0 (14) | | 6 | LO1 (15) |
| 7 | IF_SEL (16) | | 8 | RS_SEL (17) |
| 9 | EDG_SEL (18) | | 10 | GAIN_SEL (19) |
| 11 | AGC (20) | | 12 | CLIM0 (21) |
| 13 | CLIM1 (22) | | 14 | FLIM (23) |
| 15 | BOOST (24) | | 16 | LTH (25) |
| 17 | RS_A0 (44) | | 18 | RS_A1 (43) |
| 19 | RS_B1 (42) | | 20 | RS_B0 (41) |
| 21 | **VM (34), see caution** | | 22 | MDT0 (36) |
| 23 | MDT1 (37) | | 24 | TORQE0 (38) |
| 25 | TORQE1 (39) | | 26 | TORQE2 (40) |
| 27 | VSYS | | 28 | +5-12V |
| 29 | (not connected) | | 30 | GND |

These pins set the current limit (VREF), decay mode, AGC, torque and so on, and the firmware
does not touch them (see §3.3 for the ones that affect noise). Notes:

- **RESET (pin 3) only goes to the header.** Pololu documents the carrier's RESET as low by
  default, so leaving it unconnected is fine. Don't tie it high: that holds the driver at its
  initial electrical angle.
- **Pin 21 is drawn connected to the carrier's VM pin**, i.e. motor-supply potential, right
  next to logic-level pins. Verify this on the PCB before placing jumpers or wires on that
  part of the header. A slip could put motor voltage onto a 3.3 V net.

### 3.3 Driver settings that affect noise and smoothness

Motor noise has two sources: how the firmware commands the motion (fixed: see `CHANGES.md`,
"motor noise during acceleration") and how the driver turns steps into coil current. The
driver side is configured on the carrier and the J1–J4 headers, not in firmware. The facts
below are from Pololu's documentation for the carrier
(<https://www.pololu.com/product/2998>); the TB67S128FTG datasheet has the details.

| Setting | Carrier default | Header pins (J1–J4) | Recommendation |
|---|---|---|---|
| **Microstepping** | full step (MODE pulled low) | — (driven by the Pico) | 1/16, set in firmware. Finer steps = smoother, quieter low-speed motion. |
| **Decay mode** (MDT1, MDT0) | low, low = 37.5 % mixed decay | 23 (MDT1), 22 (MDT0) | Pololu recommends **both high = ADMD** (Advanced Dynamic Mixed Decay) for most applications. Tie both to 3.3 V (pin 1). **Pin 21 next to them may be at motor voltage (see above).** |
| **Active Gain Control** (AGC, CLIM0/1, FLIM, BOOST, LTH) | AGC on | 11 (AGC), 12–13 (CLIM0/1), 14 (FLIM), 15 (BOOST), 16 (LTH) | AGC lowers the current under light load (bottom limit 75 % by default) and only acts at step frequencies of 450 Hz and above. At 1/16 that's ~10.1 mm/s on x/y and ~1.1 mm/s on z. If the sound changes as an axis crosses that speed, try AGC off (pin 11 low) to compare. |
| **Current limit** | set by the carrier's potentiometer (VREF) | 2 (VREF) | Current limit (A) = VREF (V) × 1.56 with the default GAIN_SEL. Set it at or below the motor's rated current: too high makes motors louder and hotter, and microstepping only works when current limiting actually engages. Measure the current in series with one coil, in full-step mode, not at the supply. |
| **Torque multiplier** (TORQE0–2) | 100 % | 24–26 | Leave at 100 % unless you need to reduce current dynamically. |

Change one setting at a time and listen at a constant low speed and during a normal move.

### 3.4 Limit switches: H5 (X), H6 (Y), H7 (Z), JST-XH 3-pin

| Connector pin | Connection |
|---|---|
| 1 | not connected |
| 2 | GND |
| 3 | signal → MCP23S17 GPA0 (X) / GPA1 (Y) / GPA2 (Z) |

There is no external pull-up: the firmware enables the MCP23S17's internal ~100 kΩ pull-up,
and a pressed switch pulls the line to GND (**active-low**, `Mcp23s17Input` defaults).

- **Normally-open switches** work as configured.
- **Normally-closed switches** (fail-safe: a broken wire reads as "pressed") need
  `active_low = false` on the three `Mcp23s17Input` lines in `main.cpp`.
- Long switch cables next to motor wires can pick up noise through the weak pull-up. The 3 ms
  debounce filters short spikes; if false triggers persist, add a 4.7–10 kΩ external pull-up
  per switch.

### 3.5 GPIO expander: MCP23S17 (U7)

| Item | Wiring | Firmware |
|---|---|---|
| Supply | VDD = +3V3, VSS = GND | |
| Address A2..A0 | all GND | `MCP23S17(spi0, kSpiCs, 0)` |
| !RESET | +3V3 (never reset by the Pico) | |
| SPI | !CS / SCK / SI / SO = GPIO 17 / 18 / 19 / 16 | `spi0`, mode 0, 1 MHz (`kSpiBaud`) |
| INTA / INTB | GPIO 20 / GPIO 21 | unused (1 kHz polling instead) |
| GPA0..GPA2 | limit switches X, Y, Z | `Mcp23s17Input` × 3 |
| GPA3..GPA7, GPB0..GPB7 | spare, on header **J5** | free for more inputs or outputs |

**J5 (2 × 8):** odd pins 1–15 = GPB0…GPB7; even pins 2, 4, 6, 8, 10 = GPA7, GPA6, GPA5, GPA4,
GPA3; pins 12, 14, 16 = GND.

To add another switch on a spare pin, connect it between that J5 pin and a GND pin, then
create one more `Mcp23s17Input(mcp, 'A' or 'B', pin)` in `main.cpp`. Switches on port A share
the existing SPI read; one on port B adds one more SPI read per servo cycle (~30 µs).

### 3.6 Fan driver: Q1 IRLB8721 → H9, H10

- GPIO 22 (`SIG`) → 220 Ω → gate of Q1 (logic-level N-MOSFET, low-side switch).
- 10 kΩ gate pull-down: **fans are off while the Pico is unpowered or in reset.**
- Both fan connectors (H9, H10, JST-XH 2-pin) take +5-12V on pin 1 and Q1's drain on pin 2.
  D1 (1N5819) is the flyback diode, and LED3 (+ R3 150 Ω) lights when the fans are on.
- Firmware: PWM at 100 % duty (`init_fan()` in `main.cpp`). If `MotionCore::begin()` rejects
  the configuration, the firmware blinks the fans at 2.5 Hz as a fault signal.

### 3.7 Power

| Rail | Source | Feeds |
|---|---|---|
| +24V | H8 (24 V PSU input) | driver VIN (motor power), input of U4 |
| +5-12V | U4 (adjustable regulator module, set by its pot) | fans (H9, H10), header pin 28 |
| +3V3 | Pico 3V3 OUT | MCP23S17, driver logic (IOREF, ENABLE), header pin 1 |
| VSYS | Pico | header pin 27 |

---

## 4. Drive train

The drive train turns motor revolutions into millimetres. The firmware needs it for one number
per joint, `steps_per_unit`; every position, speed and limit in mm depends on it.

| Axis | Motor connector | Mechanism | Travel per motor revolution | Steps per mm (200 steps/rev × 1/16) | Firmware constant |
|---|---|---|---|---|---|
| **x** | H3 + H4 (two motors) | GT2 belt (2 mm pitch) on a 36-tooth pulley | 36 × 2 = **72 mm** | 44.44 | `kBeltMmPerRev = 36.0f * 2.0f` |
| **y** | H2 | GT2 belt (2 mm pitch) on a 36-tooth pulley | 36 × 2 = **72 mm** | 44.44 | `kBeltMmPerRev` (shared with x) |
| **z** | H1 | T8 lead screw: 2 mm pitch, 4 starts | 4 × 2 = **8 mm** (the *lead*) | 400 | `kScrewMmPerRev = 4.0f * 2.0f` |

Source: the machine's parts list, confirmed 2026-12-17. They match `mm_per_rev` in the old
chip-interface configuration (x 72, y 72, z 8), which drove the machine before firmware 0.2.0.

```
steps_per_mm = 200 full steps/rev × microsteps ÷ mm_per_rev
x, y:  200 × 16 ÷ 72 = 44.44          z:  200 × 16 ÷ 8 = 400
```

What follows from these numbers at 1/16 microstepping:

| | x, y | z |
|---|---|---|
| Resolution (one microstep) | 0.0225 mm | 0.0025 mm |
| Firmware speed ceiling (20,000 steps/s) | 450 mm/s | 50 mm/s |
| Configured `max_velocity` | 120 mm/s (100 rpm) | 20 mm/s (150 rpm) |
| Speed where the TB67's AGC starts acting (450 steps/s) | 10.1 mm/s | 1.1 mm/s |

> **Pitch is not lead.** A lead screw's *pitch* is the distance between threads; its *lead* is
> how far the nut travels per turn: lead = pitch × number of starts. The T8 screw has a 2 mm
> pitch and 4 starts, so its lead is 8 mm. Earlier code (`PosePlanner.h`, never compiled into
> the firmware) used the 2 mm pitch as if it were the lead, and a 20-tooth / 3 mm-pitch belt
> for x and y. Firmware 0.2.0 inherited those values (60 mm/rev and 2 mm/rev) until they were
> corrected here: with them, x/y moves came out 20 % long and z moves 4 × long.

If a pulley, belt or screw changes, update `kBeltMmPerRev` / `kScrewMmPerRev` in
`firmware/main.cpp` and this table, rebuild, then command a 100 mm x move and a 10 mm z move and
measure them.

---

## 5. When the board changes

The schematic is the source of truth for this implementation. When the hardware changes,
update everything in the chain together:

1. Add the new schematic PDF to `docs/hardware/` with the revision in its name
   (e.g. `kiichigo_motherboard_rev2.1_schematic.pdf`). Keep the old one; firmware versions
   in `CHANGES.md` refer to it.
2. Update `firmware/board_pins.h` (pins), then `firmware/main.cpp` (driver type, microstep
   mode, switch polarity, joint list).
3. Update this document: the header table, the pipeline diagram, the per-joint table, and the
   pin map.
4. Build, run the native and Python tests, then repeat the README's *First power-up
   checklist* on the real board.
5. Add an entry to `CHANGES.md` naming the board revision the firmware now targets.
