// kiichigo firmware: the kiichigo_motion library configured for the kiichigo board.
//
// Three TB67S128FTG-driven joints (x, y, z), one min-end limit switch per joint on an
// MCP23S17, USB CDC link to the host. All motion is commanded by the host by streaming
// setpoints (see README.md).
//
// >>> Values marked ASSUMED were inferred from the old code (the old limit-switch setup).
// >>> Check them against your machine before first motion.

#include "hardware/pwm.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"

#include "board_pins.h"
#include "kiichigo/core/HostLink.h"
#include "kiichigo/core/MotionCore.h"
#include "kiichigo/pico/Inputs.h"
#include "kiichigo/pico/MCP23S17.h"
#include "kiichigo/pico/Runtime.h"
#include "kiichigo/pico/TB67S128FTG.h"
#include "kiichigo/pico/UsbCdcStream.h"

using kiichigo::pico::TB67S128FTG;

namespace {

// ---------------------------------------------------------------------------------------
// Mechanics (joint units are millimetres)
// ---------------------------------------------------------------------------------------
// 1/16 microstepping (was 1/4 until 2026-12-14): much smoother and quieter at low speed. The MODE
// pins are driven by the Pico, so this line is the only change needed. Step-rate budget at the
// max velocities below: x/y 5,333 steps/s, z 8,000 steps/s (limit 20,000, see README).
constexpr auto kStepMode = TB67S128FTG::StepMode::Sixteenth;
constexpr float kFullStepsPerRev = 200.0f;
constexpr float kMicrosteps = static_cast<float>(TB67S128FTG::microsteps(kStepMode));

// Drive train, from the machine's parts list (see docs/hardware/kiichigo_board.md, "Drive train").
constexpr float kBeltMmPerRev = 36.0f * 2.0f;  // x, y: GT2 belt (2 mm pitch) on a 36-tooth pulley = 72 mm/rev
constexpr float kScrewMmPerRev = 4.0f * 2.0f;  // z: T8 lead screw, 2 mm pitch x 4 starts = 8 mm lead

constexpr float kXYStepsPerMm = kFullStepsPerRev * kMicrosteps / kBeltMmPerRev;  // 44.44
constexpr float kZStepsPerMm = kFullStepsPerRev * kMicrosteps / kScrewMmPerRev;   // 400

// Motor direction per joint: +1 = as wired, -1 = inverted. Checked on the machine (2026-12-10):
// x homed the right way, y and z homed away from their switches, so y and z are inverted.
// With these signs every axis has 0 at its limit switch and positive pointing away from it.
// (The second x motor on H4 shares DIR with H3: reverse it in its cable, not here.)
constexpr float kXDir = +1.0f;
constexpr float kYDir = -1.0f;
constexpr float kZDir = -1.0f;

kiichigo::pico::UsbCdcStream g_usb;

void init_fan() {
    const uint slice = pwm_gpio_to_slice_num(board::kFanPwm);
    const uint channel = pwm_gpio_to_channel(board::kFanPwm);
    gpio_set_function(board::kFanPwm, GPIO_FUNC_PWM);
    pwm_set_wrap(slice, 1000);
    pwm_set_clkdiv(slice, 4.0f);
    pwm_set_chan_level(slice, channel, 1000);  // 100 %
    pwm_set_enabled(slice, true);
}

void init_spi() {
    spi_init(spi0, board::kSpiBaud);
    spi_set_format(spi0, 8, SPI_CPOL_0, SPI_CPHA_0, SPI_MSB_FIRST);
    gpio_set_function(board::kSpiMiso, GPIO_FUNC_SPI);
    gpio_set_function(board::kSpiSck, GPIO_FUNC_SPI);
    gpio_set_function(board::kSpiMosi, GPIO_FUNC_SPI);
}

kiichigo::HomingConfig xy_homing() {
    kiichigo::HomingConfig h;
    h.enabled = true;
    h.direction = -1;          // toward the switch (positive coordinates point away from it)
    h.seek_velocity = 20.0f;   // mm/s
    h.locate_velocity = 2.0f;  // mm/s
    h.backoff = 5.0f;          // mm
    h.home_position = 0.0f;
    h.max_travel = 500.0f;     // ASSUMED: longer than the axis
    return h;
}

}  // namespace

int main() {
    stdio_init_all();
    init_fan();
    init_spi();

    // Hardware objects are function-statics: constructed here (after the SDK runtime and SPI
    // are initialised) and alive forever, which core 1 requires.
    static TB67S128FTG x_drv(board::kXDriver.dir, board::kXDriver.step, board::kXDriver.stby,
                             board::kXDriver.mode0, board::kXDriver.mode1, board::kXDriver.mode2, kStepMode);
    static TB67S128FTG y_drv(board::kYDriver.dir, board::kYDriver.step, board::kYDriver.stby,
                             board::kYDriver.mode0, board::kYDriver.mode1, board::kYDriver.mode2, kStepMode);
    static TB67S128FTG z_drv(board::kZDriver.dir, board::kZDriver.step, board::kZDriver.stby,
                             board::kZDriver.mode0, board::kZDriver.mode1, board::kZDriver.mode2, kStepMode);
    static kiichigo::pico::MCP23S17 mcp(spi0, board::kSpiCs, 0);
    static kiichigo::pico::Mcp23s17Input x_min(mcp, board::kLimitPort, board::kXLimitPin);
    static kiichigo::pico::Mcp23s17Input y_min(mcp, board::kLimitPort, board::kYLimitPin);
    static kiichigo::pico::Mcp23s17Input z_min(mcp, board::kLimitPort, board::kZLimitPin);

    // ---- Controller timing ----
    kiichigo::ControllerConfig cfg;
    cfg.step_period_us = 25;        // 40 kHz tick -> up to 20 kHz steps per joint
    cfg.servo_period_us = 1000;     // 1 kHz servo + switch polling
    cfg.stream_period_us = 10000;   // host streams at 100 Hz
    cfg.stream_prefill = 3;         // 30 ms buffer against USB jitter
    cfg.watchdog_timeout_us = 100000;
    cfg.status_period_us = 20000;   // 50 Hz status to the host

    // ---- Joints ----
    static kiichigo::JointConfig joints[3];

    joints[0].name = "x";
    joints[0].driver = &x_drv;
    joints[0].steps_per_unit = kXDir * kXYStepsPerMm;
    joints[0].max_velocity = 120.0f;      // mm/s (100 rpm on the 72 mm/rev pulleys)
    joints[0].max_acceleration = 360.0f;  // mm/s^2
    joints[0].min_switch = &x_min;
    joints[0].homing = xy_homing();
    joints[0].requires_homing = true;
    joints[0].max_start_error = 1.0f;
    // joints[0].soft_limits = true; joints[0].min_position = 0; joints[0].max_position = ???;

    joints[1] = joints[0];
    joints[1].name = "y";
    joints[1].driver = &y_drv;
    joints[1].min_switch = &y_min;
    joints[1].steps_per_unit = kYDir * kXYStepsPerMm;

    joints[2].name = "z";
    joints[2].driver = &z_drv;
    joints[2].steps_per_unit = kZDir * kZStepsPerMm;
    joints[2].max_velocity = 20.0f;       // mm/s (150 rpm on the 8 mm lead screw)
    joints[2].max_acceleration = 100.0f;  // mm/s^2
    joints[2].min_switch = &z_min;
    joints[2].homing.enabled = true;
    joints[2].homing.direction = -1;      // toward the switch
    joints[2].homing.seek_velocity = 8.0f;    // mm/s
    joints[2].homing.locate_velocity = 1.0f;  // mm/s: slow, precise second touch
    joints[2].homing.backoff = 1.0f;
    joints[2].homing.max_travel = 200.0f; // ASSUMED
    joints[2].requires_homing = true;
    joints[2].max_start_error = 0.5f;

    static kiichigo::MotionCore core(cfg, joints, 3);
    if (const char* err = core.begin()) {
        // Configuration error: blink the fan as a visible fault and stay disabled.
        (void)err;
        for (;;) {
            pwm_set_gpio_level(board::kFanPwm, 0);
            sleep_ms(200);
            pwm_set_gpio_level(board::kFanPwm, 1000);
            sleep_ms(200);
        }
    }

    static kiichigo::HostLink link(core, g_usb);
    kiichigo::pico::run(core, link);  // never returns
}
