# Tuning speed and acceleration

The shipped limits are speeds the kiichigo machine is known to handle, with plenty of torque in
reserve. This guide raises them safely. Why the limits exist is explained in [What limits speed](../concepts/speed-limits.md).

## Before you start

Every mm/s figure depends on `kBeltMmPerRev` (72: GT2 belt, 36-tooth pulley) and
`kScrewMmPerRev` (8: T8 lead screw) in `firmware/main.cpp`; see the
[drive train](../hardware/kiichigo_board.md#4-drive-train). If the mechanics change, update them
and command a 100 mm move to check.

## Ceilings

| Axis | Shipped `max_velocity` | Firmware ceiling at 1/16 | Shipped `max_acceleration` |
|---|---|---|---|
| x, y | 120 mm/s | 450 mm/s | 360 mm/s² |
| z | 20 mm/s | 50 mm/s | 100 mm/s² |

The firmware ceiling comes from the 20 kHz pulse rate. `begin()` rejects anything above it and the
fan blinks. The motor's own limit is lower in many setups, and you can only find it by testing.

## Raising `max_velocity`

1. Raise in steps: x/y 120 → 150 → 200 mm/s; z 20 → 25 → 30 mm/s.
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
