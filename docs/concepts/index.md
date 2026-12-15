# Concepts

A stepper motion system is a chain. A position the host wants at some time becomes, many layers
later, current in a motor coil. Each layer has one job and its own limits, and most problems
(noise, lost steps, overshoot, a speed ceiling) trace back to one specific layer.

```mermaid
flowchart LR
    A["Trajectory<br/><small>host</small>"] --> B["Setpoint stream<br/><small>positions every 10 ms</small>"]
    B --> C["Interpolation<br/><small>smooth curve, 1 kHz</small>"]
    C --> D["Servo<br/><small>velocity, limits</small>"]
    D --> E["Step generator<br/><small>pulses, 25 µs tick</small>"]
    E --> F["Driver<br/><small>coil current</small>"]
    F --> G["Motor<br/><small>torque, motion</small>"]
```

These pages explain each layer from the motor up: first the physics and the hardware, then
how kiichigo generates and controls motion on top of it.

| Page | Covers | Read it when |
|---|---|---|
| [Stepper motors and drivers](steppers.md) | How a stepper moves, what a driver does, the STEP/DIR interface | You're new to steppers or choosing a driver |
| [Microstepping](microstepping.md) | What it is, what it improves, what it costs, torque | Motors are noisy or rough at low speed |
| [What limits speed](speed-limits.md) | The limit stack, the torque–speed curve, which limit you hit | You want more speed, or axes skip steps |
| [Generating step pulses](step-generation.md) | Timer ticks, the phase accumulator, pulse rate, PIO | You want to understand the 20 kHz ceiling |
| [Motion control and streaming](motion-control.md) | Setpoints, buffering, interpolation, velocity, pacing | You write host code or trajectories |
| [States, limits and homing](safety.md) | The state machine, switches, homing, soft limits, watchdog | You configure a machine or debug an alarm |

The [Architecture guide](../ARCHITECTURE.md) covers the same system from the code's point of
view: which function does what, in which context, and why.
