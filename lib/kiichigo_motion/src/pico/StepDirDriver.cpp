#include "kiichigo/pico/StepDirDriver.h"

#include "hardware/gpio.h"
#include "kiichigo/core/Platform.h"

namespace kiichigo::pico {

StepDirDriver::StepDirDriver(uint8_t step_pin, uint8_t dir_pin, int enable_pin, bool enable_active_low,
                             bool invert_dir)
    : step_pin_(step_pin), dir_pin_(dir_pin), enable_pin_(enable_pin),
      enable_active_low_(enable_active_low), invert_dir_(invert_dir) {
    gpio_init(step_pin_);
    gpio_put(step_pin_, false);
    gpio_set_dir(step_pin_, GPIO_OUT);
    gpio_init(dir_pin_);
    gpio_put(dir_pin_, invert_dir_);
    gpio_set_dir(dir_pin_, GPIO_OUT);
    if (enable_pin_ >= 0) {
        gpio_init(static_cast<uint>(enable_pin_));
        gpio_put(static_cast<uint>(enable_pin_), enable_active_low_);  // start disabled
        gpio_set_dir(static_cast<uint>(enable_pin_), GPIO_OUT);
    }
}

KIICHIGO_HOT void StepDirDriver::step_high() { gpio_put(step_pin_, true); }
KIICHIGO_HOT void StepDirDriver::step_low() { gpio_put(step_pin_, false); }
KIICHIGO_HOT void StepDirDriver::set_direction(bool forward) { gpio_put(dir_pin_, forward != invert_dir_); }

void StepDirDriver::set_enabled(bool enabled) {
    if (enable_pin_ >= 0) gpio_put(static_cast<uint>(enable_pin_), enabled != enable_active_low_);
}

}  // namespace kiichigo::pico
