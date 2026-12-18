# Quick start

Flash the firmware, install the Python package and make your first move. No hardware
yet? Skip to [the simulator](#no-hardware-use-the-simulator).

## 1. Flash the firmware

Download the `.uf2` for your Pico from the
[latest release](https://github.com/mohas95/kiichigoMotion/releases/latest):

| Board | File |
|---|---|
| Raspberry Pi Pico 2 W (the kiichigo board's default) | `kiichigoMotion-<version>-pico2_w.uf2` |
| Raspberry Pi Pico 2 | `kiichigoMotion-<version>-pico2.uf2` |
| Raspberry Pi Pico W | `kiichigoMotion-<version>-pico_w.uf2` |
| Raspberry Pi Pico | `kiichigoMotion-<version>-pico.uf2` |

Hold BOOTSEL while plugging the Pico into USB, then copy the file to the **RP2350** (Pico 2 / 2 W)
or **RPI-RP2** (Pico / Pico W) drive that appears. The Pico restarts with the new firmware.
`SHA256SUMS` in the release checks a download (`sha256sum -c SHA256SUMS --ignore-missing`), and
`picotool info <file>.uf2` shows a file's version.

!!! note "It boots Disabled"
    The drivers start in standby and nothing moves until the host enables them.

??? info "Building the firmware yourself"
    You need the Pico SDK toolchain. The Raspberry Pi Pico VS Code extension installs everything.

    ```bash
    git clone https://github.com/mohas95/kiichigoMotion.git
    cd kiichigoMotion
    cmake -S . -B build            # board defaults to pico2_w; -DPICO_BOARD=pico | pico_w | pico2
    cmake --build build -j
    ```

    The result is `build/firmware/kiichigoFirmware.uf2`. Without the VS Code extension or
    `PICO_SDK_PATH`, CMake downloads Pico SDK 2.1.1, the release the official builds use. Use one
    build folder per board (`-B build-pico`): CMake remembers a folder's board.

## 2. Install the Python package

Use the **same version as the firmware**: the host refuses a controller with a different
protocol version. Install the wheel attached to the same release:

```bash
pip install https://github.com/mohas95/kiichigoMotion/releases/download/v<version>/kiichigo-<version>-py3-none-any.whl
```

or, from a checkout of the same version, `pip install -e host/python`. `kiichigo.__version__`
shows the installed version.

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
    Check directions, travel lengths and the drive train (belt pulleys, lead screw) in
    `firmware/main.cpp` against your machine. Work through the [first power-up checklist](first-power-up.md)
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
