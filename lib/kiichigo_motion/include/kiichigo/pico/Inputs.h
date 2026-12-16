#pragma once
/// @file
/// @brief DigitalInput implementations for limit switches on the Pico.

#include <cstdint>

#include "kiichigo/hal/DigitalInput.h"
#include "kiichigo/pico/MCP23S17.h"

namespace kiichigo::pico {

/// A switch on a Pico GPIO pin.
class GpioInput : public DigitalInput {
public:
    /// Internal pull resistor to enable on the pin.
    enum class Pull : uint8_t { None, Up, Down };

    /// Configures the pin as an input.
    /// @param pin GPIO number.
    /// @param active_low true for a switch that pulls the pin to GND when pressed (use Pull::Up).
    /// @param pull internal pull resistor.
    GpioInput(uint8_t pin, bool active_low = true, Pull pull = Pull::Up);
    /// True when the switch is pressed.
    bool read() override;

private:
    uint8_t pin_;
    bool active_low_;
};

/// A switch on an MCP23S17 expander pin. All inputs on the same port share one SPI read per
/// `max_age_us` window (see MCP23S17::read_port_cached()).
class Mcp23s17Input : public DigitalInput {
public:
    /// Configures the expander pin as an input.
    /// @param mcp the expander; must outlive this object.
    /// @param port 'A' or 'B'.
    /// @param pin 0..7.
    /// @param active_low true for a switch that pulls the pin to GND when pressed.
    /// @param pullup enable the expander's internal ~100 kΩ pull-up. The MCP23S17 has no
    ///        pull-downs: for active-high switches use an external pull-down and `pullup = false`.
    /// @param max_age_us reuse a port reading younger than this.
    Mcp23s17Input(MCP23S17& mcp, char port, uint8_t pin, bool active_low = true, bool pullup = true,
                  uint32_t max_age_us = 500);
    /// True when the switch is pressed.
    bool read() override;

private:
    MCP23S17& mcp_;
    char port_;
    uint8_t pin_;
    bool active_low_;
    uint32_t max_age_us_;
};

}  // namespace kiichigo::pico
