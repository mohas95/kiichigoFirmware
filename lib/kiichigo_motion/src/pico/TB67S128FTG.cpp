#include "kiichigo/pico/TB67S128FTG.h"

#include "hardware/gpio.h"
#include "kiichigo/core/Platform.h"

namespace kiichigo::pico {

namespace {
void init_out(uint8_t pin, bool level) {
    gpio_init(pin);
    gpio_put(pin, level);
    gpio_set_dir(pin, GPIO_OUT);
}
}  // namespace

TB67S128FTG::TB67S128FTG(uint8_t dir_pin, uint8_t step_pin, uint8_t stby_pin,
                         uint8_t mode0_pin, uint8_t mode1_pin, uint8_t mode2_pin, StepMode mode)
    : dir_pin_(dir_pin), step_pin_(step_pin), stby_pin_(stby_pin), mode_(mode) {
    init_out(stby_pin_, false);  // standby (de-energised) until the motion core enables us
    init_out(step_pin_, false);
    init_out(dir_pin_, true);

    // MODE2..MODE0 = binary mode index (same mapping as the original firmware:
    // Full=000, Half=001, Quarter=010, 1/8=011, 1/16=100, 1/32=101, 1/64=110, 1/128=111).
    const uint8_t bits = static_cast<uint8_t>(mode);
    init_out(mode0_pin, bits & 0x1);
    init_out(mode1_pin, bits & 0x2);
    init_out(mode2_pin, bits & 0x4);
}

KIICHIGO_HOT void TB67S128FTG::step_high() { gpio_put(step_pin_, true); }
KIICHIGO_HOT void TB67S128FTG::step_low() { gpio_put(step_pin_, false); }
KIICHIGO_HOT void TB67S128FTG::set_direction(bool forward) { gpio_put(dir_pin_, forward); }

// STBY is active low: high = running, low = standby.
void TB67S128FTG::set_enabled(bool enabled) { gpio_put(stby_pin_, enabled); }

}  // namespace kiichigo::pico
