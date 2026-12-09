#pragma once
// Toshiba TB67S128FTG stepper driver (STEP/DIR + STBY + MODE0..2).
//
// The microstep mode is set once in the constructor, while the chip is in standby.
// set_enabled(true) releases STBY; set_enabled(false) puts the chip in standby (motor
// de-energised). Other pins (AGC, TBLKAB, ...) are left to the board's hardware strapping.

#include <cstdint>

#include "kiichigo/hal/StepperDriver.h"

namespace kiichigo::pico {

class TB67S128FTG : public StepperDriver {
public:
    enum class StepMode : uint8_t { Full, Half, Quarter, Eighth, Sixteenth, ThirtySecond, SixtyFourth, OneTwentyEighth };

    TB67S128FTG(uint8_t dir_pin, uint8_t step_pin, uint8_t stby_pin,
                uint8_t mode0_pin, uint8_t mode1_pin, uint8_t mode2_pin,
                StepMode mode = StepMode::Quarter);

    // Microsteps per full step for a mode (1, 2, 4 ... 128). Use it to compute steps_per_unit.
    static constexpr uint32_t microsteps(StepMode m) { return 1u << static_cast<uint8_t>(m); }
    StepMode step_mode() const { return mode_; }

    void step_high() override;
    void step_low() override;
    void set_direction(bool forward) override;
    void set_enabled(bool enabled) override;

private:
    uint8_t dir_pin_, step_pin_, stby_pin_;
    StepMode mode_;
};

}  // namespace kiichigo::pico
