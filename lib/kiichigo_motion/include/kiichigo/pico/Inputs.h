#pragma once
// DigitalInput implementations for limit switches on the Pico.

#include <cstdint>

#include "kiichigo/hal/DigitalInput.h"
#include "kiichigo/pico/MCP23S17.h"

namespace kiichigo::pico {

// A switch on a Pico GPIO.
class GpioInput : public DigitalInput {
public:
    enum class Pull : uint8_t { None, Up, Down };

    // active_low: true for a switch that pulls the pin to GND when pressed (use Pull::Up).
    GpioInput(uint8_t pin, bool active_low = true, Pull pull = Pull::Up);
    bool read() override;

private:
    uint8_t pin_;
    bool active_low_;
};

// A switch on an MCP23S17 pin. All inputs on the same port share one SPI read per
// `max_age_us` window (see MCP23S17::read_port_cached).
class Mcp23s17Input : public DigitalInput {
public:
    // pullup: enable the expander's internal 100k pull-up (the MCP23S17 has no pull-downs;
    // for active-high switches use an external pull-down and pullup = false).
    Mcp23s17Input(MCP23S17& mcp, char port, uint8_t pin, bool active_low = true, bool pullup = true,
                  uint32_t max_age_us = 500);
    bool read() override;

private:
    MCP23S17& mcp_;
    char port_;
    uint8_t pin_;
    bool active_low_;
    uint32_t max_age_us_;
};

}  // namespace kiichigo::pico
