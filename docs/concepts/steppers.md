# Stepper motors and drivers

A stepper motor moves in fixed increments and holds its position without feedback. The driver
turns simple logic pulses into the coil currents that make those increments happen. Together they
give position control by counting, as long as the motor always has enough torque.

## How a stepper moves

The common "hybrid" stepper (NEMA 17, NEMA 23) has a toothed, magnetised rotor and **two coils**,
called phases A and B. Energising the coils in sequence pulls the rotor from one stable position
to the next.

- A standard motor has **200 full steps per revolution**: 1.8° per step.
- The full-step sequence energises the phases in four states (A+, B+, A−, B−), and each state
  change is one step. Four steps cover one electrical cycle.
- **Holding torque** is the torque the motor resists with while energised and stationary. It is
  the headline number on a datasheet, and the most the motor can ever deliver.
- **Detent torque** is the small cogging felt when turning an unpowered motor by hand.

The motor has no idea where it is. Position is known only by counting the steps sent to it. If
the load needs more torque than the motor can give, the rotor slips to a different stable
position: a **lost (skipped) step**. The count is then wrong until the axis is homed again.
That's what "open loop" means.

## What the driver does

A coil is an inductor with resistance. Its torque depends on its **current**, not its voltage.
A modern driver is a **current-regulating chopper**:

1. It runs from a supply voltage well above the coil's rated voltage (kiichigo uses 24 V).
2. It switches that voltage onto the coil and measures the current through a sense resistor.
3. When the current reaches its set limit, it lets the current decay, then switches on again,
   tens of thousands of times a second.

The high voltage makes current rise quickly after every step, which is what keeps torque up at
speed (see [What limits speed](speed-limits.md)). The chopping keeps the current, and so the coil
heating, at the set limit.

**Decay mode** decides how the current falls during each chop cycle: slowly (through the coil),
quickly (back into the supply), or a mix. The choice affects how faithfully the current follows
its target, which you hear as smoothness or whine. Drivers such as the TB67S128FTG offer an
automatic mixed mode (ADMD) that adapts per cycle.

## The STEP/DIR interface

Almost every stepper driver takes the same logic signals:

| Signal | Meaning |
|---|---|
| **STEP** | Each rising edge moves the motor one (micro)step. |
| **DIR** | Level sets the direction of the next steps. |
| **ENABLE / STANDBY** | Energises or releases the coils. |
| **MODE** pins | Microstepping resolution. See [Microstepping](microstepping.md). |

A pulse is only recognised if it meets the driver's timing minimums. For the TB67S128FTG:

| Parameter | Minimum / maximum |
|---|---|
| STEP high time | ≥ 300 ns |
| STEP low time | ≥ 250 ns |
| STEP frequency | ≤ 200 kHz |

DIR must also be stable for a short setup time before the next step edge. kiichigo changes DIR in
one 25 µs tick and steps no earlier than the next one, which is far beyond any driver's setup
time. Its pulses are 25 µs high and at least 25 µs low, roughly 80 times the minimum.

!!! note "Pulse width does not set the speed limit"
    The driver's 200 kHz maximum is a separate rating, not 1 ÷ (300 ns + 250 ns). On kiichigo the
    pulse rate is set by the firmware's timer: see [Generating step pulses](step-generation.md).

## Setting the current limit

The current limit is the most important driver setting. Too low and the motor loses torque and
skips; too high and it runs hot and loud.

- Set it **at or below the motor's rated current** per phase.
- On the Pololu TB67S128FTG carrier, with the default gain setting:
  $I_{limit} = V_{REF} \times 1.56$, with VREF set by the potentiometer.
- Measure current in series with one coil in full-step mode, not at the power supply. The supply
  current is much lower than the coil current because the chopper acts as a step-down converter.

## The TB67S128FTG on kiichigo

| Feature | Value | On kiichigo |
|---|---|---|
| Microstepping | Full step to 1/128 | 1/16, set by the Pico through MODE0–2 |
| Logic | 3.3 V or 5 V | 3.3 V |
| Motor supply | Up to about 44 V | 24 V |
| Decay | Fixed mixed (default 37.5 %) or ADMD | Set on headers J1–J4 |
| Active Gain Control | Lowers current under light load, above 450 Hz | Default on |
| On/off | STANDBY pin | `TB67S128FTG::set_enabled()` |

Wiring, header pins and recommended settings are in the
[kiichigo board reference](../hardware/kiichigo_board.md#31-stepper-drivers-4-tb67s128ftg-carriers-u1-u6-u8-u3).

## Sources

- [Pololu TB67S128FTG carrier](https://www.pololu.com/product/2998): pinout, current limit, decay and AGC settings.
- Toshiba TB67S128FTG datasheet: timing and electrical ratings.
