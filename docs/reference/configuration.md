# Configuration

All configuration is plain C++ structs filled in before `MotionCore::begin()`. Defaults come
from `include/kiichigo/core/Config.h`.

## `ControllerConfig`

| Field | Default | Meaning |
|---|---|---|
| `step_period_us` | 25 | Step generator tick. Max step rate per joint = 1 / (2 × tick) = 20 kHz. |
| `servo_period_us` | 1000 | Servo, interpolation and switch-polling period. |
| `stream_period_us` | 10000 | Expected time between setpoints (changeable at runtime). |
| `stream_prefill` | 3 | Setpoints buffered before playback starts (latency vs jitter tolerance). |
| `watchdog_timeout_us` | 100000 | Starved this long while RUNNING → decelerate to a stop. |
| `position_gain` | 50 | Position-error correction (1/s) on top of velocity feed-forward. |
| `status_period_us` | 20000 | STATUS report period. |
| `switch_debounce` | 3 | Consecutive servo samples needed to change a switch state. |
| `clear_homed_on_disable` | true | De-energised steppers can be moved by hand, so forget homing. |

## `JointConfig`

| Field | Meaning |
|---|---|
| `name` | Shown to the host (≤ 16 characters). |
| `driver` | `StepperDriver*`. |
| `steps_per_unit` | Motor steps (with microstepping) per joint unit. Negative inverts the joint. |
| `max_velocity`, `max_acceleration` | Hard limits on everything the joint does. |
| `soft_limits`, `min_position`, `max_position` | Enforced once homed. Keep them inside the switches. |
| `min_switch`, `max_switch` | Optional `DigitalInput*`. |
| `homing` | A `HomingConfig`, below. |
| `requires_homing` | Refuse streams until homed or `set_position`'d. |
| `max_start_error` | The first setpoint of a stream must be this close to the current position. |

## `HomingConfig`

| Field | Meaning |
|---|---|
| `enabled` | The joint can be homed. |
| `direction` | −1: toward `min_switch`, +1: toward `max_switch`. |
| `seek_velocity` | Fast approach and back-off speed. |
| `locate_velocity` | Slow, precise second approach. |
| `backoff` | Distance to clear the switch, and the final rest offset. |
| `home_position` | Position assigned at the switch trigger point. |
| `max_travel` | Fail (`HOMING_FAILED` alarm) if the switch isn't found within this. |

## Validation

`begin()` checks the whole configuration and returns a message for the first problem, or
`nullptr` if it is valid. It checks, among other things, that:

- `max_velocity` is reachable by the step generator (no more than 0.5 steps per tick);
- soft limits have `min_position < max_position`;
- homing has a switch on the side it homes toward, and its velocities don't exceed `max_velocity`;
- `switch_debounce` is at least 1.

The kiichigo firmware blinks the fan when validation fails.

## Joint units

Every position, velocity and acceleration (in configuration, on the wire and in Python) is in
**joint units**, chosen per joint: mm, degrees, radians, revolutions. The only place units meet
motor steps is `steps_per_unit`, which includes microstepping and gearing.
