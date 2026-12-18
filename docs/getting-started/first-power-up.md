# First power-up checklist

A few values in `firmware/main.cpp` are marked **ASSUMED** (homing travel lengths). They were
inferred from the old firmware and must be checked against your machine before you trust homing. Check the board
itself against the [kiichigo board reference](../hardware/kiichigo_board.md) (pin map, switch
wiring, driver headers).

Work through these in order.

1. **Units and steps per unit.** Joints are in **millimetres**. x and y use a GT2 belt on
   36-tooth pulleys (72 mm/rev); z uses a T8 lead screw with an 8 mm lead. All use 200
   steps/rev at 1/16 microstepping (`kStepMode`). These come from the machine's parts list (see
   [drive train](../hardware/kiichigo_board.md#4-drive-train)). Command a 100 mm move and
   measure it. If it isn't 100 mm, fix `kBeltMmPerRev` / `kScrewMmPerRev`.

    !!! tip
        For a lead screw use the **lead** (pitch × starts), not the pitch: a T8 screw has a
        2 mm pitch but an 8 mm lead. Every speed and position scales with these numbers.

2. **Direction.** With the motors enabled, run `ctl.set_position({"x": 0})`, then
   `ctl.move_to({"x": 5})`. If x moves toward its switch, the axis is inverted: flip its sign
   in `kXDir` / `kYDir` / `kZDir`. Repeat for each joint. **Do this before homing.** On the
   current machine x is as wired and y and z are inverted.

3. **Homing direction.** The switches are assumed to be at the **min** end (`direction = -1`).

4. **`max_travel`.** Homing gives up after this distance. Set it a little longer than the axis.

5. **Soft limits.** These are off until you know your travel. When you enable them, keep
   `min_position` *above* the switch trigger point (for example 1 mm), or clamped motion will
   hit the switch and raise an alarm. Set `max_position` a few mm short of the far end: kiichigo
   has no switch there.

6. **Driver settings.** Motor noise and smoothness also depend on the TB67S128FTG's decay mode,
   Active Gain Control and current limit. These are set on the board, not in firmware: see
   [driver settings](../hardware/kiichigo_board.md#33-driver-settings-that-affect-noise-and-smoothness).

7. **Speeds.** The limits are x/y 120 mm/s and 360 mm/s², z 20 mm/s and 100 mm/s²: speeds the
   machine is known to handle. To raise them safely, see [Tuning speed and acceleration](../guides/tuning.md).

If `begin()` rejects the configuration, the kiichigo firmware blinks the fan. Common causes are a
`max_velocity` above the step generator's limit, or homing without a switch on that side.
