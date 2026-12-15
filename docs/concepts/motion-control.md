# Motion control and setpoint streaming

kiichigo splits motion control between two computers. The **host** decides *where* each joint
should be over time. The **Pico** decides *how* to get each motor there: smoothly, within its
limits, and safely. They are connected by a stream of absolute positions.

## The layers

```mermaid
flowchart TB
    subgraph HOST["Host"]
        P["Planner<br/>kinematics, trajectories, sensors"]
    end
    subgraph PICO["Pico, core 1"]
        I["Interpolation<br/>smooth curve between setpoints"]
        S["Servo, 1 kHz<br/>velocity: feed-forward + correction,<br/>velocity, acceleration and soft limits"]
        G["Step generator, 40 kHz<br/>velocity → STEP pulses"]
    end
    P -- "absolute positions<br/>every 10 ms" --> I --> S --> G
    G -. "step count = position" .-> S
```

| Layer | Runs on | Rate | Decides |
|---|---|---|---|
| Planner | Host | Any | The trajectory: where each joint should be, as a function of time |
| Setpoint stream | Host → Pico | 100 Hz | Samples of that trajectory |
| Interpolation | Pico | 1 kHz | A smooth path and velocity between samples |
| Servo | Pico | 1 kHz | The velocity to command, within every limit |
| Step generator | Pico | 40 kHz | When each step pulse happens |

## Why stream setpoints

A CNC controller receives a move ("go to X at speed F") and plans it itself. That works for
straight lines and arcs, but a robot needs motion the controller can't know about: inverse
kinematics, trajectories from a planner, teleoperation, reacting to sensors.

With **setpoint streaming**, the host can run any of that and only sends the result: an absolute
target for every joint, at a fixed rate. The Pico doesn't need to understand the motion, only to
follow it. Because positions are absolute, a lost or late setpoint costs one sample, never a
permanent offset.

## Buffering and pacing

The host and the Pico never synchronise their clocks. The **Pico's clock sets the pace**: it takes
exactly one setpoint from a buffer every 10 ms. The host's only job is to keep that buffer from
running dry or overflowing.

```
time (ms)   0    10   20   30   40   50   60   70   80   90   100
            |----|----|----|----|----|----|----|----|----|----|
host sends  #0   #1  #2    #3   #4  #5     #6  #7   #8  #9
Pico takes            #0   #1   #2   #3   #4   #5   #6   #7   #8
waiting     1    1    2    1    2    2    1    2    2    2    1
```

- **Prefill.** Playback starts once 3 setpoints are queued (`stream_prefill`). The buffer absorbs
  USB and operating-system jitter, so irregular sending never reaches the motors. The cost is
  latency: about 30 ms from the host choosing a position to the motor reaching it.
- **Pacing.** Every STATUS frame (each 20 ms) reports `queue_level` and `last_seq`. The PC's clock
  and the Pico's crystal differ by tens of ppm, so `Controller.stream()` nudges its sending rate by
  0.5% whenever the level is above or below 4 (prefill + 1).
- **Commands skip the queue.** STOP, ESTOP and HOME travel in a separate command queue and take
  effect within 1 ms.
- **When the host goes quiet.** An empty buffer holds the last target (`STREAM_UNDERRUN`). After
  100 ms with nothing (`watchdog_timeout`), the Pico decelerates to a stop (`WATCHDOG_STOP`). An
  unplugged cable or a crashed script stops the machine.

## Interpolation

Setpoints arrive every 10 ms, but the servo runs every 1 ms. Between two setpoints the Pico
follows a **monotone cubic** (Hermite) curve:

- Its slope at each setpoint comes from the neighbouring setpoints, so **velocity is continuous**
  across segments. Straight lines between setpoints would make the velocity jump every 10 ms,
  which the acceleration limit turns into audible bursts.
- The slopes are limited (Fritsch–Carlson) so the curve **never swings past a setpoint**. At a
  peak, or when the stream stops, the slope is zero. A joint resting against a switch therefore
  never swings backward into it.

The curve's derivative is the **feed-forward velocity**: the speed the trajectory itself asks for.

## How velocity is decided

Every millisecond the servo computes, per joint:

$$
v = v_{ff} + \operatorname{sign}(e)\,\min\!\left(K_p |e|,\ \sqrt{2 \times 0.8 \times a_{max} |e|}\right)
$$

- $v_{ff}$ is the feed-forward from the interpolated curve. When tracking well it does almost
  all the work.
- $e$ is the position error: where the curve is, minus where the joint is (including the
  fraction of a step the step generator has covered).
- $K_p |e|$ corrects small errors ($K_p$ = `position_gain`, 50/s: a 1 mm error adds 50 mm/s).
- The square-root term is the fastest speed from which the joint can still stop within $|e|$ at
  80% of its maximum acceleration. It takes over for large errors and prevents overshoot.

Then the limits apply, in order: `max_velocity`, soft-limit braking, limit switches, and finally
`max_acceleration`. Whatever comes out is the velocity the step generator produces for the next
millisecond.

## Following and lag

If the trajectory asks for more than the limits allow, the joint **lags** and catches up when the
trajectory slows. It never jumps. But it also can't see the future: a trajectory that stops
abruptly at speed overshoots by the stopping distance $v^2 / 2a$ before settling. Trajectories that
start and end at rest, like `move_to()`'s minimum-jerk profile, don't have this problem. See the
[roadmap](../roadmap.md) for the planned host-side fix.

## Starting and ending a stream

- The **first setpoint** must be within `max_start_error` of the joint's current position, or the
  stream is rejected (`START_TOO_FAR`). This catches streams in the wrong coordinate frame. Use
  `move_to()` to reach the start of a trajectory first.
- `stop(drain=True)` plays out everything queued, then settles exactly on the last setpoint.
  `stream()` and `move_to()` do this for you.
- `stop(drain=False)` decelerates at maximum acceleration now and discards the queue.

The full playback logic is in [Architecture §8](../ARCHITECTURE.md#8-stream-playback), and the
servo pipeline in [§7](../ARCHITECTURE.md#7-the-servo-loop).
