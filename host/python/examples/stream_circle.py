"""Stream a custom trajectory: a circle in the x/y plane.

This is the pattern for any robot motion: compute absolute joint positions as a function of
time on the host (inverse kinematics, trajectory optimisation, teleoperation...) and let
Controller.stream() send them at the controller's fixed rate.

    python3 stream_circle.py /dev/ttyACM0
"""

import math
import sys

from kiichigo import Controller

CENTER = (60.0, 60.0)  # mm
RADIUS = 30.0          # mm
PERIOD = 4.0           # seconds per revolution
LAPS = 2


def main(port: str) -> None:
    with Controller(port) as ctl:
        ctl.enable()
        if not all(ctl.status.homed(i) for i in range(ctl.n_joints)):
            ctl.home()

        # Get to the start of the circle smoothly first: a stream must start near the
        # current position (max_start_error).
        z = ctl.status.position[2]
        ctl.move_to([CENTER[0] + RADIUS, CENTER[1], z])

        # Ramp the angular speed up and down over the first/last second to avoid a velocity
        # step. Each ramp covers half the angle of a full-speed second, so adding one ramp
        # duration makes the total angle exactly LAPS * 2 pi (ends where it started).
        ramp = 1.0
        total = LAPS * PERIOD + ramp
        w = 2 * math.pi / PERIOD

        def angle(t: float) -> float:
            # integral of a linear ramp in angular velocity
            if t < ramp:
                return w * t * t / (2 * ramp)
            if t > total - ramp:
                tr = total - t
                return w * (total - ramp) - w * tr * tr / (2 * ramp)
            return w * (t - ramp / 2)

        def circle(t: float):
            a = angle(min(t, total))
            return [CENTER[0] + RADIUS * math.cos(a), CENTER[1] + RADIUS * math.sin(a), z]

        print(f"streaming {LAPS} laps ...")
        ctl.stream(circle, duration=total)
        print("finished at", [round(p, 3) for p in ctl.status.position])


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0")
