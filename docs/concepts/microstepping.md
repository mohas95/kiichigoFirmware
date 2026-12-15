# Microstepping

Microstepping splits each full step into smaller ones by driving the two coils with
**sine- and cosine-shaped currents** instead of on/off pulses. The rotor settles at positions
between the full steps. Motion becomes smoother and quieter, at the cost of more pulses per
millimetre.

## How it works

In full-step mode each coil's current jumps straight between full positive and full negative,
and the rotor snaps from one position to the next. Each snap excites vibration, which you hear as
noise and roughness at low speed.

With microstepping the driver steps the coil currents through a sine table: at 1/16 there are
16 current levels per full step. Each STEP pulse moves one entry along the table, so the
magnetic field rotates in small increments and the rotor follows almost continuously.

| Microstepping | Pulses per motor rev | x/y steps per mm (60 mm/rev) | z steps per mm (2 mm/rev) |
|---|---|---|---|
| 1/4 | 800 | 13.3 | 400 |
| 1/16 (kiichigo) | 3,200 | 53.3 | 1,600 |
| 1/32 | 6,400 | 106.7 | 3,200 |
| 1/128 | 25,600 | 426.7 | 12,800 |

## What it improves

- **Low-speed smoothness and noise.** Each pulse is a small movement, so the motor is pushed
  gently and often instead of hard and rarely. Moving kiichigo from 1/4 to 1/16 removed the
  grinding sound during acceleration (see the [changelog](../changelog.md)).
- **Resonance.** Steppers have a resonant speed band, often in the low hundreds of full steps
  per second, where vibration builds up and can stall the motor. Smoother excitation drives that
  resonance much less.
- **Resolution.** Positions can be commanded in finer increments.

## What it does not improve

- **Accuracy.** Microstep positions depend on the motor's construction and the load. A motor
  rated ±5% of a full step stays about that accurate whatever the microstepping.
- **Torque at speed.** See below.

## Microstepping and torque

It's a common belief that microstepping costs torque. That mixes up two different torques.

**Torque while moving stays about the same.** It is set by coil current and supply voltage, and
microstepping changes neither. The driver sends the same current, shaped as a sine wave, so the
torque–speed curve is nearly identical at 1/4, 1/16 or 1/128.

- Some drivers energise both coils at full current in full-step mode, giving up to about 40% more
  torque than sine-wave microstepping. That's the real origin of the belief.
- At high speed the current can't follow the fine sine shape anyway, so the difference shrinks
  further.

**The torque per microstep is much smaller.** The torque that resists a load pushing the shaft
off one exact microstep is roughly

$$
T_{\mu step} \approx T_{hold} \times \sin\!\left(\frac{90^\circ}{N}\right)
$$

where $N$ is the microstep factor.

| Microstepping | Torque per microstep |
|---|---|
| Full step | 100% |
| 1/4 | 38% |
| 1/16 | 9.8% |
| 1/128 | 1.2% |

So at fine settings, friction or load can keep the shaft from landing exactly on every
microstep. The motor only loses a whole step once the load exceeds its full torque.

## The cost: pulse rate

Finer microstepping multiplies the number of pulses needed for the same shaft speed:

$$
f_{pulse} = \frac{\text{RPM}}{60} \times 200 \times N
$$

| Microstepping | Pulses/s at 375 RPM |
|---|---|
| 1/4 | 5 kHz |
| 1/16 | 20 kHz |
| 1/32 | 40 kHz |
| 1/128 | 160 kHz |

kiichigo's step generator produces at most 20 kHz per joint, so at 1/16 it tops out at 375 RPM.
Going to 1/32 would halve that ceiling. See [What limits speed](speed-limits.md) and
[Generating step pulses](step-generation.md).

## A side effect on the TB67S128FTG

Active Gain Control only acts at step frequencies of 450 Hz and above. Finer microstepping
reaches 450 Hz at a lower shaft speed: about 8.4 mm/s on x/y at 1/16. If the sound of an axis
changes as it passes that speed, AGC is the likely cause.

## On kiichigo

The MODE pins are wired to the Pico, so microstepping is one line in `firmware/main.cpp`
(`kStepMode`). Changing it changes steps per mm automatically. Speeds in mm/s stay the same, but
the firmware ceiling moves.
