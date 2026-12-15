# States, limits and homing

A stepper machine has no idea where it is until it is told, and it will happily drive into a
frame if asked. The controller's safety features exist to make both of those impossible to get
wrong silently: a state machine that refuses unsafe commands, limit switches, homing, soft limits
and a watchdog.

## The state machine

```mermaid
stateDiagram-v2
    [*] --> Disabled: boot
    Disabled --> Idle: ENABLE 1
    Idle --> Disabled: ENABLE 0
    Idle --> Running: setpoints ready
    Idle --> Homing: HOME
    Running --> Idle: drain finished
    Running --> Stopping: STOP / watchdog
    Homing --> Idle: all joints homed
    Homing --> Stopping: STOP
    Stopping --> Idle: at rest
    Running --> Alarm: ESTOP / limit switch
    Homing --> Alarm: ESTOP / limit switch /<br/>switch not found
    Stopping --> Alarm: ESTOP / limit switch
    Idle --> Alarm: ESTOP
    Alarm --> Idle: CLEAR_ALARM
```

| State | Meaning | Drivers |
|---|---|---|
| `DISABLED` | Boot state. Motors de-energised; can be turned by hand. | Off |
| `IDLE` | Holding position, waiting for setpoints or a command. | On |
| `RUNNING` | Playing the setpoint stream. | On |
| `HOMING` | Running the homing sequence. | On |
| `STOPPING` | Decelerating to rest at maximum acceleration. | On |
| `ALARM` | Halted by a fault. Rejects motion until cleared. | Unchanged |

- **ESTOP** goes to Alarm from any state.
- **Disabling while moving is refused** (`BAD_STATE`): stop first.
- **Alarms stop instantly**, without deceleration, so steps may be lost. Any joint that was moving
  loses its *homed* flag and must be re-homed (or given a position with `set_position()`).
- **Disabling forgets homing** by default (`clear_homed_on_disable`), because de-energised
  motors can be moved by hand.

## Limit switches

A limit switch tells the controller a joint has reached a known physical point. On kiichigo each
axis has one, at the min end, read through an MCP23S17 expander.

```mermaid
flowchart LR
    SW["Switch<br/>to GND"] --> EX["MCP23S17<br/>pull-up, active-low"]
    EX --> RD["DigitalInput::read()<br/>true = pressed"]
    RD --> DB["Debounce<br/>3 samples at 1 kHz"]
    DB --> DEC{"Moving toward<br/>a pressed switch?"}
    DEC -- "Idle" --> BLK["Motion refused"]
    DEC -- "Running, Stopping,<br/>Homing" --> AL["LIMIT_SWITCH alarm<br/>every joint stops"]
    DEC -- "moving away" --> OK["Allowed"]
```

- **Debouncing.** A switch must read the same value for `switch_debounce` consecutive samples
  (3 ms) before its state changes. That rejects electrical spikes. Worst-case detection delay is
  about 4 ms: 0.4 mm of extra travel at 100 mm/s, plus the switch's own over-travel.
- **Moving away is always allowed**, so you can always drive off a pressed switch.
- **Recovering from an alarm:** `clear_alarm()`, drive away from the switch, re-home.
- The library only sees the `DigitalInput` interface. A switch on a Pico pin (`GpioInput`) or on
  an expander (`Mcp23s17Input`) behaves the same.

!!! tip "Normally-closed switches fail safe"
    A broken wire on a normally-open switch reads as "not pressed", so the axis never sees its
    limit. A normally-closed switch reads a broken wire as "pressed". On kiichigo, set
    `active_low = false` on the switch inputs to use normally-closed switches.

## Homing

Homing finds each joint's zero by driving it to its switch. kiichigo uses a **two-touch**
sequence, run for every requested joint at the same time:

```
 seek fast  ◀──────────── until switch pressed (fails after max_travel)
 decelerate
 back off   ──────────▶   until released, then `backoff` further
 locate     ◀── slow ──   until pressed again  → position := home_position  (precise)
 move off   ──────────▶   to home_position + backoff, then HOMED
```

The fast approach finds the switch quickly but triggers late (detection delay × speed). The slow
second approach triggers almost exactly at the switch's actuation point, which makes homing
repeatable. The joint then moves off so it doesn't rest on the switch. If the switch isn't found
within `max_travel`, the controller raises a `HOMING_FAILED` alarm.

Joints with `requires_homing = true` refuse streams (`NOT_HOMED`) until they are homed, or until
their position is declared with `set_position()`, which is useful for joints without switches.

## Soft limits

With `soft_limits = true`, once a joint is homed:

- every setpoint is clamped to `[min_position, max_position]`, reported once per stream with
  `SOFT_LIMIT_CLAMPED`;
- the servo never commands a velocity it couldn't brake from before reaching a limit:
  $v \le \sqrt{2 a_{max} d}$, where $d$ is the distance left.

Keep soft limits **inside** the switches. If `min_position` sits at the switch's trigger point,
clamped motion presses the switch and raises an alarm. On kiichigo, a few tenths of a mm to 1 mm
inside is enough.

!!! warning "kiichigo has no far-end switches"
    Each axis has only a min switch, and soft limits ship turned off. Until you set
    `max_position`, nothing stops a bad setpoint from driving an axis into its far end. See the
    [first power-up checklist](../getting-started/first-power-up.md).

## The watchdog

If the setpoint buffer runs empty while Running, the controller holds the last target
(`STREAM_UNDERRUN`). If nothing arrives for `watchdog_timeout` (100 ms), it decelerates to a stop
(`WATCHDOG_STOP`). A crashed host script or an unplugged cable stops the machine within about
a tenth of a second.

The detailed logic (which command is accepted in which state, the homing phase machine) is in
[Architecture §9](../ARCHITECTURE.md#9-state-machine-limits-and-homing).
