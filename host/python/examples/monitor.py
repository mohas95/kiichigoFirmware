"""Print the controller's status and events (read-only, safe to run alongside nothing else).

    python3 monitor.py /dev/ttyACM0
"""

import sys
import time

from kiichigo import Controller


def main(port: str) -> None:
    with Controller(port, on_event=lambda e: print("EVENT", e.describe())) as ctl:
        names = ctl.joint_names
        print("INFO", ctl.info)
        while True:
            s = ctl.wait_status()
            pos = " ".join(f"{n}={p:9.3f}" for n, p in zip(names, s.position))
            print(f"{s.state.name:9s} alarm={s.alarm.name:13s} homed={s.homed_mask:03b} "
                  f"min={s.min_switch_mask:03b} queue={s.queue_level:2d} {pos}", end="\r")
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0")
    except KeyboardInterrupt:
        print()
