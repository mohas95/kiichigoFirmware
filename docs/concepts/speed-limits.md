# What limits speed

Several limits stack up, and the lowest one sets the real top speed. In most stepper machines
that is the **motor's torque**, which falls as speed rises. On kiichigo the configured
`max_velocity` is lowest today, and at 1/16 microstepping the firmware's pulse rate may come
before the motor does.

## The limit stack

| Limit | Set by | kiichigo value (1/16) |
|---|---|---|
| Configured `max_velocity` | `firmware/main.cpp` | x/y 100 mm/s, z 5 mm/s |
| Firmware pulse rate | 25 µs tick → 20,000 pulses/s | x/y 375 mm/s, z 12.5 mm/s (375 RPM) |
| Driver step frequency | TB67S128FTG rating | 200 kHz, 10× above the firmware |
| Motor torque at speed | motor, supply voltage, current limit | unknown until tested |
| Mechanics | load, belt stretch, resonance, lead-screw whip | unknown until tested |

## Why torque falls with speed

<figure markdown>
<svg viewBox="0 0 520 260" width="100%" style="max-width:560px" role="img" aria-label="Illustrative stepper torque-speed curve">
  <g fill="none" stroke="currentColor" stroke-width="1.2" opacity="0.6">
    <line x1="60" y1="20" x2="60" y2="210"/>
    <line x1="60" y1="210" x2="500" y2="210"/>
  </g>
  <path d="M60,60 L170,62 C230,66 270,95 320,135 C370,172 420,190 495,198" fill="none" stroke="#f2c200" stroke-width="3"/>
  <path d="M60,150 L495,150" fill="none" stroke="currentColor" stroke-width="1.5" stroke-dasharray="6 5" opacity="0.8"/>
  <circle cx="335" cy="150" r="5" fill="#e05a47"/>
  <g font-size="13" fill="currentColor" font-family="inherit">
    <text x="20" y="25">torque</text>
    <text x="440" y="235">speed</text>
    <text x="70" y="50">flat: coil reaches full current</text>
    <text x="370" y="100">falling: inductance</text>
    <text x="370" y="116">and back-EMF</text>
    <text x="70" y="143">torque the load needs</text>
    <text x="345" y="140" fill="#e05a47">skips / stalls here</text>
  </g>
</svg>
<figcaption>Illustrative torque–speed curve. A motor's datasheet gives the real one for a given supply voltage and driver.</figcaption>
</figure>

On every step the driver pushes current into a coil, and the coil fights back in two ways:

- **Inductance.** Current takes time to rise in a coil, roughly in proportion to $L / V$
  (coil inductance over supply voltage). At low speed it has plenty of time to reach the set
  value. At high speed the next step arrives first, so average current, and torque, drop.
- **Back-EMF.** A spinning motor is also a generator. Its voltage opposes the supply and grows
  with speed, leaving less voltage to push current in.

Where the available torque falls below what the load needs, the motor skips steps or stalls.

## What moves the motor's limit

| Factor | Effect |
|---|---|
| **Supply voltage** | The biggest lever. Higher voltage drives current in faster, so torque holds to a higher speed. 12 V → 24 V is a large gain. |
| **Current limit** | Too low reduces torque at every speed. |
| **Motor inductance** | A low-inductance motor keeps its torque to a higher speed (and needs a driver that can supply its current). |
| **Load** | More mass or friction needs more torque, so the motor gives out sooner. |
| **Acceleration** | Accelerating a mass needs extra torque on top of friction. Many skipped steps happen while accelerating, not at top speed. |

## Which limit you hit

Convert everything to shaft RPM to compare:

$$
\text{RPM}_{max} = \frac{f_{pulse,max}}{200 \times N} \times 60
$$

At 1/16, 20 kHz gives 6.25 rev/s = **375 RPM** on every kiichigo axis: 375 mm/s on x/y with
60 mm/rev belts, 12.5 mm/s on z with a 2 mm lead screw. A typical NEMA 17 at 24 V usually still
has useful torque at 375 RPM, so on kiichigo the firmware ceiling may come first. If the motors
are still strong there, 1/8 microstepping doubles the ceiling to 750 RPM.

| Symptom | Limit reached |
|---|---|
| The axis skips steps or stalls; re-homing shows drift | Motor torque (or acceleration) |
| `begin()` rejects `max_velocity`; the fan blinks | Firmware pulse rate |
| Vibration, noise or skipping in a narrow speed band only | Resonance (mechanics, driver settings) |

## When a move asks for more than the limit

- The servo loop clamps velocity to `max_velocity` and acceleration to `max_acceleration`. The
  axis falls behind the setpoints, then catches up when the trajectory slows down.
- The firmware raises no error for this lag. There is no following-error event yet.
- Position is tracked as a step count plus a fraction of a step, so a clamped move still ends in
  the right place. If the motor itself skips, the count stays wrong until the next homing.

To raise the limits on your machine, follow [Tuning speed and acceleration](../guides/tuning.md).
