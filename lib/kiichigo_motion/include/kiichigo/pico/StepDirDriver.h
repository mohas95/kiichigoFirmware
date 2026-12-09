#pragma once
// Generic STEP/DIR(/ENABLE) driver on Pico GPIOs. Works for A4988, DRV8825, TMC2209 in
// step/dir mode, DM542 etc. Configure microstepping on the driver itself (jumpers/pins) and
// include it in JointConfig::steps_per_unit.

#include <cstdint>

#include "kiichigo/hal/StepperDriver.h"

namespace kiichigo::pico {

class StepDirDriver : public StepperDriver {
public:
    static constexpr int kNoPin = -1;

    // enable_pin: kNoPin if the driver is always enabled.
    // enable_active_low: most drivers use an active-low ~EN pin.
    // invert_dir: flip the DIR level (alternative to a negative steps_per_unit).
    StepDirDriver(uint8_t step_pin, uint8_t dir_pin, int enable_pin = kNoPin,
                  bool enable_active_low = true, bool invert_dir = false);

    void step_high() override;
    void step_low() override;
    void set_direction(bool forward) override;
    void set_enabled(bool enabled) override;

private:
    uint8_t step_pin_, dir_pin_;
    int enable_pin_;
    bool enable_active_low_, invert_dir_;
};

}  // namespace kiichigo::pico
