# Python host

The `kiichigo` package (`host/python/`) talks to the controller over USB. It handles framing,
acknowledgements, status and pacing, so your code deals only in joint positions.

```bash
pip install -e host/python
```

## The API at a glance

```python
import math
from kiichigo import Controller, State, AlarmError

ctl = Controller("/dev/ttyACM0", on_event=lambda e: print(e.describe()))

ctl.info                 # joints (names, limits), stream period, buffer size ...
ctl.status               # latest STATUS: state, positions, velocities, homed, switches
ctl.wait_status()        # block for the next STATUS
ctl.ping()               # round-trip time (s)

ctl.enable() / ctl.disable()
ctl.home()  /  ctl.home(["z"])
ctl.set_position({"x": 0.0})            # declare position, marks homed (Idle/Disabled)
ctl.move_to({"x": 50, "z": 3})          # minimum-jerk move; duration from joint limits
ctl.move_to([10, 10, 1], duration=2.0)

# Any trajectory: a function of time returning absolute positions
ctl.stream(lambda t: [50 + 20 * math.sin(t), 40, 3], duration=10.0)

ctl.stop()  /  ctl.stop(drain=True)
ctl.estop();  ctl.clear_alarm()
ctl.set_stream_period(0.005)            # 200 Hz (Idle/Disabled only)
```

## How calls behave

- **Commands block** until the controller acknowledges them, and raise `CommandError` when
  refused (for example `BAD_STATE` or `NOT_HOMED`).
- **Positions** are a list in joint order, or a `{name: value}` dict. Joints missing from a dict
  keep their current position.
- **`move_to()`** plans a minimum-jerk move that starts and ends at rest. Without a `duration`,
  it picks one from each joint's `max_velocity` and `max_acceleration`, using half of them by
  default (`speed_fraction = 0.5`).
- **`stream()`** sends on an absolute schedule and nudges its rate using the controller's buffer
  level, so clock drift between host and Pico never empties or overflows the buffer. It raises
  `AlarmError` if an alarm happens mid-stream, and ends with `stop(drain=True)`.

!!! warning "Send trajectories the motors can follow"
    The controller clamps velocity and acceleration but does not plan around them. A stream that
    stops abruptly at speed overshoots the target by its stopping distance. Use `move_to()` or a
    profile that starts and ends at rest. See [Roadmap](../roadmap.md).

## Live control

For teleoperation or closed-loop control, send setpoints yourself:

```python
period = ctl.info.stream_period_us / 1e6
next_t = time.monotonic()
while running:
    ctl.send_setpoint(next_positions())    # exactly once per period
    next_t += period                       # absolute schedule: no drift
    time.sleep(max(0.0, next_t - time.monotonic()))
ctl.stop(drain=True)
```

Keep to the stream period. Late setpoints cause brief holds (`STREAM_UNDERRUN`); silence for
100 ms stops the machine (`WATCHDOG_STOP`). How the buffer and pacing work is explained in
[Motion control and streaming](../concepts/motion-control.md).

## Examples

`host/python/examples/` has three scripts:

| Script | What it shows |
|---|---|
| `home_and_move.py` | Enable, home, point-to-point moves |
| `stream_circle.py` | Streaming a continuous trajectory |
| `monitor.py` | Printing status and events live |
