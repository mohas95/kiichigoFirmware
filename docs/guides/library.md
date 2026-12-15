# Using the library in your own project

`lib/kiichigo_motion/` is hardware-agnostic. The kiichigo firmware is one configuration of it;
your robot can be another. You provide drivers, switches and a transport through three small
interfaces, fill in a configuration, and hand control to the runtime.

## Add it to your build

```cmake
# your CMakeLists.txt (Pico SDK project)
add_subdirectory(path/to/kiichigo_motion)
target_link_libraries(my_robot kiichigo_motion)
pico_enable_stdio_usb(my_robot 1)
```

## A minimal firmware

One joint, a generic STEP/DIR driver and a switch wired to a Pico pin:

```cpp
#include "pico/stdlib.h"
#include "kiichigo/core/HostLink.h"
#include "kiichigo/core/MotionCore.h"
#include "kiichigo/pico/Inputs.h"
#include "kiichigo/pico/Runtime.h"
#include "kiichigo/pico/StepDirDriver.h"
#include "kiichigo/pico/UsbCdcStream.h"

int main() {
    stdio_init_all();

    // Objects used by core 1 must live forever: make them static.
    static kiichigo::pico::StepDirDriver shoulder_drv(/*step*/2, /*dir*/3, /*enable*/4);  // e.g. TMC2209
    static kiichigo::pico::GpioInput shoulder_min(/*pin*/10);                          // switch to GND

    static kiichigo::JointConfig joints[1];
    joints[0].name = "shoulder";
    joints[0].driver = &shoulder_drv;
    joints[0].steps_per_unit = 200 * 16 * 5 / 360.0f;   // 1/16 microstep, 5:1 gearbox, degrees
    joints[0].max_velocity = 90;                         // deg/s
    joints[0].max_acceleration = 360;                    // deg/s^2
    joints[0].min_switch = &shoulder_min;
    joints[0].homing.enabled = true;
    joints[0].homing.seek_velocity = 20;
    joints[0].homing.locate_velocity = 2;
    joints[0].homing.backoff = 3;
    joints[0].homing.home_position = -90;                // switch is at -90 deg
    joints[0].requires_homing = true;

    kiichigo::ControllerConfig cfg;                      // defaults are a good start

    static kiichigo::MotionCore core(cfg, joints, 1);
    if (core.begin() != nullptr) { /* config error: report it */ }

    static kiichigo::pico::UsbCdcStream usb;
    static kiichigo::HostLink link(core, usb);
    kiichigo::pico::run(core, link);                     // core 1: motion, core 0: host link
}
```

`begin()` returns `nullptr` when the configuration is valid, or a message describing the first
problem it finds. Every field is described in the [configuration reference](../reference/configuration.md).

## The hardware interfaces

The three interfaces live in `include/kiichigo/hal/`:

| Interface | Implement it for | Shipped implementations |
|---|---|---|
| `StepperDriver` | a driver chip | `StepDirDriver` (generic STEP/DIR/EN), `TB67S128FTG` |
| `DigitalInput` | a switch source | `GpioInput`, `Mcp23s17Input` |
| `ByteStream` | a host transport | `UsbCdcStream` (UART or TCP are easy to add) |

Rules for your own implementations:

- `step_high`, `step_low` and `set_direction` run inside the 40 kHz step interrupt. Make each a
  single GPIO write, and mark it `KIICHIGO_HOT` (from `kiichigo/core/Platform.h`) so it runs from RAM.
- `DigitalInput::read()` runs at 1 kHz on core 1. It returns `true` when the switch is pressed.
  A short SPI transaction is fine there.

!!! danger "Don't `printf`"
    The host protocol is binary. In firmware that uses `UsbCdcStream`, stray text corrupts frames.

## Keeping core 0 for your own work

Instead of `run()`, start motion on core 1 and poll the link from your own loop:

```cpp
kiichigo::pico::start_motion_core(core);
while (true) {
    link.poll(time_us_64());
    // your own work here, kept short
}
```

The [Architecture guide](../ARCHITECTURE.md#14-maintainers-cookbook) has recipes for adding a
driver chip, a switch source, a transport or a host command.
