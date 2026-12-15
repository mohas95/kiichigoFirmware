# Tuning speed and acceleration

The shipped limits are deliberately conservative. This guide raises them safely on the kiichigo
machine. Why the limits exist is explained in [What limits speed](../concepts/speed-limits.md).

## Before you start

Check `kBeltMmPerRev` (60) and `kScrewMmPerRev` (2) in `firmware/main.cpp`. Both are
**ASSUMED**, and every mm/s figure depends on them. Command a 100 mm move and measure it.

## Ceilings

| Axis | Shipped `max_velocity` | Firmware ceiling at 1/16 | Shipped `max_acceleration` |
|---|---|---|---|
| x, y | 100 mm/s | 375 mm/s | 300 mm/s² |
| z | 5 mm/s | 12.5 mm/s | 25 mm/s² |

The firmware ceiling comes from the 20 kHz pulse rate. `begin()` rejects anything above it and the
fan blinks. The motor's own limit is lower in many setups, and you can only find it by testing.

## Raising `max_velocity`

1. Raise in steps: x/y 100 → 150 → 200 mm/s; z 5 → 7 → 9 mm/s.
2. After each step, rebuild and flash, then make several fast moves across the full travel.
3. **Re-home and check where each axis lands.** Positions are open loop, so a skipped step only
   shows up as drift. If an axis drifted, go back down.
4. Settle 20–30% below the speed where skipping starts, as a margin for load and temperature.

!!! note "y copies x"
    In `main.cpp`, `joints[1] = joints[0]` copies every x setting to y. Set y's limits after that
    line if y needs its own.

!!! warning "z is a lead screw"
    A long, thin screw can whip or resonate at speed. Raise z more cautiously than x and y.

## Faster moves without new limits

`move_to()` and the hortis motion plugin use `speed_fraction = 0.5`, so moves peak near half of
`max_velocity`. Raising `speed_fraction` to 0.7–0.8 speeds moves up while the limits stay put. Try
this first.

## Acceleration

Short moves never reach top speed, so `max_acceleration` decides how quick they feel.
Acceleration is also the most common cause of skipped steps: test it the same way, with re-homing.

## Other things that move the limit

- **Supply voltage:** higher voltage keeps torque up to a higher speed.
- **Current limit (VREF):** too low lowers torque at every speed.
- **Driver decay and Active Gain Control:** affect smoothness and noise. See
  [driver settings](../hardware/kiichigo_board.md#33-driver-settings-that-affect-noise-and-smoothness).
- **Microstepping:** finer settings lower the firmware ceiling; see
  [Microstepping](../concepts/microstepping.md).
