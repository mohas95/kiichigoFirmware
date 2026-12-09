#pragma once
// A boolean input such as a limit switch.
//
// read() must return the *logical* state: true when the switch is pressed / active,
// regardless of whether the wiring is active-low or active-high. Concrete classes handle
// polarity. read() is called once per servo cycle (default 1 kHz) from the motion core,
// so it may do a short bus transaction (e.g. SPI to a GPIO expander) but must not block
// for long. Debouncing is done by the motion core.

namespace kiichigo {

class DigitalInput {
public:
    virtual ~DigitalInput() = default;
    virtual bool read() = 0;
};

}  // namespace kiichigo
