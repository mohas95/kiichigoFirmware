#pragma once
/// @file
/// @brief StepDirDriver: a generic STEP/DIR/ENABLE driver on Pico GPIOs.

#include <cstdint>

#include "kiichigo/hal/StepperDriver.h"

namespace kiichigo::pico {

/// Generic STEP/DIR(/ENABLE) driver on Pico GPIOs. Works for A4988, DRV8825, TMC2209 in
/// step/dir mode, DM542 and similar. Configure microstepping on the driver itself (jumpers or
/// pins) and include it in JointConfig::steps_per_unit.
class StepDirDriver : public StepperDriver {
public:
    /// Pin value meaning "not connected".
    static constexpr int kNoPin = -1;

    /// Configures the pins as outputs, driver disabled.
    /// @param step_pin STEP GPIO.
    /// @param dir_pin DIR GPIO.
    /// @param enable_pin ENABLE GPIO, or kNoPin if the driver is always enabled.
    /// @param enable_active_low most drivers use an active-low ~EN pin.
    /// @param invert_dir flip the DIR level (alternative to a negative steps_per_unit).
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
