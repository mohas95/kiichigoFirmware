# Roadmap and limitations

Known limitations of the current release, and what is planned for each.

## Infeasible trajectories overshoot

The controller assumes the host sends a trajectory the motors can physically follow. If a stream
stops abruptly at speed, as a constant-velocity (linear) ramp does, the Pico only sees the stop
when it arrives. It then needs its stopping distance (speed² ÷ 2 × max_acceleration) to brake, so
it overshoots before settling on the target.

Measured in the simulator on x (300 mm/s²), for a 20 mm linear move:

| Speed | Overshoot |
|---|---|
| 10 mm/s | 0.19 mm |
| 25 mm/s | 1.1 mm |
| 50 mm/s | 5.3 mm |

`move_to()` is not affected (0.006 mm, rounding to the nearest step) because its minimum-jerk
profile starts and ends at zero velocity. Soft limits and switches still protect the machine.

**Planned fix, host side only:**

- `Controller.move_linear()`: a trapezoidal profile (accelerate, cruise, decelerate at the limit)
  that stops exactly on the target.
- A feasibility check in `Controller.stream()` that samples the trajectory and warns or raises if
  it needs more velocity or acceleration than a joint allows.

## Other limitations

| Limitation | Detail | Possible change |
|---|---|---|
| Interpolation uses only positions | The cubic between setpoints infers velocities from neighbouring setpoints. | Setpoints carrying the host's velocity would allow lower stream rates (a protocol change). |
| Open loop | Positions are step counts, with no encoder feedback. Lost steps go unnoticed until the next homing. | Encoder support, or a following-error event. |
| Step rate capped at 20 kHz per joint | Set by the 25 µs timer tick. | A PIO step generator: higher rates, no timer jitter. See [Generating step pulses](concepts/step-generation.md). |
| MCP23S17 interrupt pin unused | GPIO 20 is wired; switches are polled at 1 kHz instead. | Fine at current speeds. |
| One global stream | Stream period and prefill are shared by all joints. | Per-group streams. |
| No ROS integration | | A ROS 2 `ros2_control` hardware interface would sit naturally on top of the protocol. |
