# Quick start

Build the firmware, flash it, install the Python package and make your first move. No hardware
yet? Skip to [the simulator](#no-hardware-use-the-simulator).

## 1. Build and flash the firmware

You need the Pico SDK 2.1.x toolchain. The Raspberry Pi Pico VS Code extension installs everything.

```bash
git clone git@github.com:mohas95/kiichigoFirmware.git
cd kiichigoFirmware
cmake -S . -B build            # board defaults to pico2_w (set -DPICO_BOARD=pico for RP2040)
cmake --build build -j
```

Hold BOOTSEL, plug in the Pico and copy `build/firmware/kiichigoFirmware.uf2` onto it.

!!! note "It boots Disabled"
    The drivers start in standby and nothing moves until the host enables them.

## 2. Install the Python package

```bash
pip install -e host/python      # installs `kiichigo` + pyserial
```

## 3. Make your first move

```python
from kiichigo import Controller

with Controller("/dev/ttyACM0") as ctl:      # Windows: "COM5"
    print(ctl.joint_names)                   # ['x', 'y', 'z']
    ctl.enable()                             # energise the motors
    ctl.home()                               # home every joint that has homing configured
    ctl.move_to({"x": 50, "y": 20})          # smooth point-to-point move (mm)
    ctl.disable()
```

Or run an example: `python3 host/python/examples/home_and_move.py /dev/ttyACM0`.

!!! warning "Before you home on real hardware"
    Several values in `firmware/main.cpp` are marked **ASSUMED**: belt and lead-screw pitch,
    directions, travel lengths. Work through the [first power-up checklist](first-power-up.md)
    before trusting homing.

## No hardware? Use the simulator

```bash
cmake -S tests -B build-tests && cmake --build build-tests
./build-tests/kiichigo_sim                  # prints: serial port: /dev/pts/5
python3 host/python/examples/home_and_move.py /dev/pts/5
```

The simulator runs the **same** `MotionCore` and `HostLink` code as the firmware, in real time,
with simulated motors and limit switches (Linux and macOS). See [Simulator and tests](testing.md).

## Next steps

- [First power-up checklist](first-power-up.md): verify units, directions and limits on your machine.
- [Python host guide](../guides/python-host.md): every `Controller` call, streaming and live control.
- [Concepts](../concepts/index.md): how steppers, drivers and setpoint streaming work.
