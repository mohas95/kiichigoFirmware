#pragma once
/// @file
/// @brief Switch interface: a boolean input such as a limit switch.

namespace kiichigo {

/// A boolean input such as a limit switch.
///
/// Shipped implementations: pico::GpioInput (a Pico pin) and pico::Mcp23s17Input (a pin on
/// an MCP23S17 expander). Debouncing is done by MotionCore, not here.
class DigitalInput {
public:
    virtual ~DigitalInput() = default;

    /// Returns the *logical* state: true when the switch is pressed / active, whether the
    /// wiring is active-low or active-high (concrete classes handle polarity).
    ///
    /// Called once per servo cycle (default 1 kHz) on the motion side. It may do a short bus
    /// transaction (e.g. SPI to a GPIO expander) but must not block for long.
    virtual bool read() = 0;
};

}  // namespace kiichigo
