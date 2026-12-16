#pragma once
/// @file
/// @brief Driver interface: a step/direction stepper driver.

namespace kiichigo {

/// Hardware interface for a step/direction stepper driver. Implement it for any driver chip.
///
/// MotionCore calls step_high(), step_low() and set_direction() from the step-tick interrupt
/// (40 kHz by default): make each a single GPIO write, with no logging and no blocking, and
/// mark the definitions `KIICHIGO_HOT` so they run from RAM. set_enabled() is called from the
/// servo loop.
///
/// Microstepping, current and other chip settings belong in the concrete class's constructor;
/// MotionCore only needs JointConfig::steps_per_unit to include them.
///
/// Shipped implementations: pico::StepDirDriver (generic STEP/DIR/EN), pico::TB67S128FTG.
class StepperDriver {
public:
    virtual ~StepperDriver() = default;

    /// Drives the STEP pin high (starts a step pulse). Called from the step interrupt.
    virtual void step_high() = 0;
    /// Drives the STEP pin low (ends a step pulse). Called from the step interrupt.
    virtual void step_low() = 0;

    /// Sets the direction of the following steps. `forward == true` means "positive step
    /// count" for MotionCore. If an axis moves the wrong way, flip it with a negative
    /// JointConfig::steps_per_unit or the driver's invert option rather than rewiring.
    /// Called from the step interrupt, at least one tick before the next step.
    virtual void set_direction(bool forward) = 0;

    /// `true`: energise the motor (holding torque); `false`: de-energise / standby.
    virtual void set_enabled(bool enabled) = 0;
};

}  // namespace kiichigo
