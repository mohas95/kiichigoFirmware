#include "kiichigo/pico/Inputs.h"

#include "hardware/gpio.h"

namespace kiichigo::pico {

GpioInput::GpioInput(uint8_t pin, bool active_low, Pull pull) : pin_(pin), active_low_(active_low) {
    gpio_init(pin_);
    gpio_set_dir(pin_, GPIO_IN);
    gpio_disable_pulls(pin_);
    if (pull == Pull::Up) gpio_pull_up(pin_);
    if (pull == Pull::Down) gpio_pull_down(pin_);
}

bool GpioInput::read() { return gpio_get(pin_) != active_low_; }

Mcp23s17Input::Mcp23s17Input(MCP23S17& mcp, char port, uint8_t pin, bool active_low, bool pullup,
                             uint32_t max_age_us)
    : mcp_(mcp), port_(port), pin_(uint8_t(pin & 0x07)), active_low_(active_low), max_age_us_(max_age_us) {
    mcp_.pin_mode(port_, pin_, true);
    mcp_.set_pullup(port_, pin_, pullup);
    mcp_.set_polarity(port_, pin_, false);
}

bool Mcp23s17Input::read() {
    const bool level = (mcp_.read_port_cached(port_, max_age_us_) >> pin_) & 0x01;
    return level != active_low_;
}

}  // namespace kiichigo::pico
