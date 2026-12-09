#pragma once
// Hardware interface for a step/direction stepper driver.
//
// Implement this for any driver chip. The motion core calls these methods:
//   * step_high / step_low / set_direction  -> from the step-tick interrupt (keep them tiny:
//     a single GPIO write, no logging, no blocking)
//   * set_enabled                           -> from the servo loop
//
// Microstepping, current setting etc. are driver specific and belong in the concrete
// class's constructor; the motion core only needs steps_per_unit to already include it.

namespace kiichigo {

class StepperDriver {
public:
    virtual ~StepperDriver() = default;

    virtual void step_high() = 0;
    virtual void step_low() = 0;

    // forward == true means "positive step count" for the motion core. If the axis moves
    // the wrong way, flip it with a negative JointConfig::steps_per_unit or the driver's
    // invert option rather than rewiring.
    virtual void set_direction(bool forward) = 0;

    // true: energise the motor (holding torque); false: de-energise / standby.
    virtual void set_enabled(bool enabled) = 0;
};

}  // namespace kiichigo
