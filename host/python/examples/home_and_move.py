"""Enable, home, do a few point-to-point moves, then disable.

    python3 home_and_move.py /dev/ttyACM0
"""

import sys

from kiichigo import Controller


def main(port: str) -> None:
    with Controller(port, on_event=lambda e: print("  event:", e.describe())) as ctl:
        print("joints:", ctl.joint_names, "| stream period:", ctl.info.stream_period_us, "us")
        print(f"ping: {ctl.ping() * 1000:.1f} ms")

        ctl.enable()
        print("homing...")
        ctl.home()
        print("homed at", [round(p, 3) for p in ctl.status.position])

        for target in ({"x": 50, "y": 20}, {"z": 10}, {"x": 10, "y": 60, "z": 2}):
            print("move to", target)
            ctl.move_to(target)  # duration picked from the joint limits
            print("  at", [round(p, 3) for p in ctl.status.position])

        ctl.move_to({"x": 5, "y": 5, "z": 1}, duration=3.0)
        ctl.disable()
        print("done")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0")
