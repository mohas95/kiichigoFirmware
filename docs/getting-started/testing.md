# Simulator and tests

The core library (`MotionCore`, `HostLink`, framing) includes no Pico SDK headers, so it builds
and runs on a desktop. That makes two things possible: tick-accurate unit tests, and a
real-time simulator that looks like a real board to host code.

## Run the tests

```bash
# C++ core: 26 tick-accurate simulation tests (tracking, limits, homing, watchdog, protocol)
cmake -S tests -B build-tests && cmake --build build-tests
./build-tests/kiichigo_tests

# Python: protocol tests + end-to-end against the C++ core in the simulator
pip install pytest
KIICHIGO_SIM=build-tests/kiichigo_sim python3 -m pytest host/python/tests -v

# Cross-check: Python decodes frames produced by the C++ HostLink
KIICHIGO_FRAMES_OUT=/tmp/frames.bin ./build-tests/kiichigo_tests
KIICHIGO_FRAMES=/tmp/frames.bin python3 -m pytest host/python/tests/test_protocol.py
```

## Use the simulator

```bash
./build-tests/kiichigo_sim                  # prints: serial port: /dev/pts/5
python3 host/python/examples/home_and_move.py /dev/pts/5
```

`kiichigo_sim` opens a pseudo-terminal and runs the firmware's `MotionCore` and `HostLink` in
real time, with simulated drivers and limit switches. Any host code that works against the
simulator works against the board. It runs on Linux and macOS.

## Keep the core portable

Hardware access belongs behind the `hal/` interfaces (`StepperDriver`, `DigitalInput`,
`ByteStream`). If core code includes a Pico SDK header, the tests and the simulator stop
building. How the tests are built is covered in
[Architecture §13](../ARCHITECTURE.md#13-tests-and-the-simulator).
