# Generating step pulses

The step generator turns a commanded velocity into a train of STEP pulses. It decides *when*
each pulse happens, so it sets both the maximum pulse rate and the timing precision of every
step. kiichigo uses a timer interrupt on the CPU; the Pico's PIO hardware is the main alternative.

## Ticks

kiichigo's generator is an interrupt that runs every **25 µs**, called a **tick** (40,000 ticks
per second). On each tick, for each joint, it does one thing:

1. If the STEP pin was raised on the previous tick, lower it.
2. If the direction changed, set DIR and do nothing else this tick (DIR setup time).
3. Otherwise, advance the joint's phase accumulator. If it wraps, raise STEP and count the step.

A step needs at least two ticks, one high and one low, which gives the ceiling:

$$
f_{max} = \frac{1}{2 \times 25\,\mu s} = 20{,}000 \text{ pulses/s per joint}
$$

## The phase accumulator (DDA)

Each joint has a 32-bit accumulator. Every tick, the joint's **rate** is added to it, and each
time it wraps past $2^{32}$ the joint takes one step. The rate comes from the servo loop:

$$
\text{rate} = v \times \text{steps\_per\_unit} \times t_{tick} \times 2^{32}
$$

Picture a wheel with $2^{32}$ positions that turns by `rate` every tick: one step per full turn.

```
phase  2^32 ┤        /|        /|        /|
            │      /  |      /  |      /  |
            │    /    |    /    |    /    |
          0 ┼──/──────┴──/─────┴──/──────┴──▶ ticks
STEP           ┌┐        ┌┐        ┌┐
            ───┘└────────┘└────────┘└────────
```

**Example: x at 100 mm/s.** At 53.33 steps/mm that is 5,333 steps/s, or 0.133 steps per tick.
The accumulator wraps every 7.5 ticks on average, so steps come alternately 7 and 8 ticks apart
(175 and 200 µs). The fraction carries over in the accumulator, so the **average rate is exact**;
each individual step is placed on the 25 µs grid, up to one tick early or late. That placement
error is the generator's timing jitter.

### Why this design

- **Every joint steps from the same clock**, so joints stay synchronised by construction.
- **Integer-only and short.** No floating point and no division in the interrupt, so it finishes
  well inside 25 µs on both the RP2040 (no FPU) and the RP2350.
- **Sub-step position for free.** The accumulator shows how far a joint is toward its next step,
  so the servo loop sees a smooth position instead of one that jumps a step at a time. Starting
  the accumulator at half a step means a physical step fires exactly when the commanded position
  crosses a half-step boundary, so the motor is always at the commanded position rounded to the
  nearest step.
- **Testable on a PC.** The same function runs in the simulator and the unit tests.

## Why 20 kHz is enough on kiichigo

| Microstepping | Pulses/s at 375 RPM |
|---|---|
| 1/4 | 5 kHz |
| 1/16 (kiichigo) | 20 kHz |
| 1/32 | 40 kHz |
| 1/128 | 160 kHz |

At 1/16, 20 kHz is 375 RPM, about where a typical NEMA 17 on 24 V is still usable. Higher pulse
rates matter in three cases:

- **Finer microstepping at normal speeds.** Quieter, smoother motion without lowering the top speed.
- **Fast motors.** A low-inductance stepper on 36–48 V can run at 1,000–2,000 RPM: 53–107 kHz at 1/16.
- **Closed-loop steppers and servo drives** with STEP/DIR inputs, which take thousands of counts
  per revolution at up to 3,000 RPM: often hundreds of kHz.

## CPU timer vs PIO

The RP2040 and RP2350 have **PIO** blocks: small state machines that toggle pins on exact clock
cycles, independent of the CPU.

| | CPU timer tick (kiichigo now) | PIO |
|---|---|---|
| Timing resolution | 25 µs | One clock cycle (about 7 ns at 150 MHz) |
| Max pulse rate | 20 kHz per joint | Up to the driver's 200 kHz |
| CPU cost | 40,000 interrupts/s on core 1 | The CPU only refills timing queues |
| Affected by software delays | Yes | No, once timings are queued |
| Code complexity | One small C++ function | PIO assembly (32 instructions per block) and queue feeding |
| Reading position back | Counter is in software | Must come back from the hardware |
| Testable on a PC | Yes (simulator, unit tests) | No, needs hardware or an emulator |
| Resources | One timer | One state machine per joint (8 on RP2040, 12 on RP2350) |

PIO becomes worth it for finer microstepping, faster motors, a servo drive, or if testing shows
the motors are still strong at 375 RPM. It is on the [roadmap](../roadmap.md). Shortening the
tick (`step_period_us`) is the other option, at the cost of more CPU load on core 1; measure the
interrupt time on hardware first.

The full per-tick algorithm and its timing guarantees are in
[Architecture §6](../ARCHITECTURE.md#6-the-step-generator-dda).
