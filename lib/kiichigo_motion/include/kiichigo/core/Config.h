#pragma once
/// @file
/// @brief Configuration structures: ControllerConfig, JointConfig, HomingConfig.
///
/// Fill these in your firmware before MotionCore::begin(); firmware/main.cpp is a complete
/// example.
///
/// "Joint units" are whatever you choose per joint (mm, degrees, radians, revolutions...).
/// The only place units meet steps is steps_per_unit. Every position, velocity and
/// acceleration in this file and on the wire is in joint units.

#include <cstdint>

#include "kiichigo/hal/DigitalInput.h"
#include "kiichigo/hal/StepperDriver.h"

namespace kiichigo {

/// How a joint finds its zero. Part of JointConfig.
///
/// The sequence: seek fast toward the switch, back off until it releases, approach again
/// slowly, latch home_position at the trigger, then move off by backoff. After homing the
/// joint rests at `home_position - direction * backoff`, just off the switch.
struct HomingConfig {
    bool enabled = false;           ///< the joint can be homed
    int8_t direction = -1;          ///< -1: home toward min_switch, +1: toward max_switch
    float seek_velocity = 10.0f;    ///< fast approach / back-off speed (units/s, positive)
    float locate_velocity = 2.0f;   ///< slow second approach (units/s, positive)
    float backoff = 2.0f;           ///< distance to clear the switch after each touch (units)
    float home_position = 0.0f;     ///< position assigned at the switch trigger point
    float max_travel = 1000.0f;     ///< give up (HomingFailed alarm) after this much travel
};

/// Everything MotionCore needs to know about one joint.
struct JointConfig {
    /// Name shown to the host (16 characters at most).
    const char* name = "joint";
    /// The driver for this joint's motor. Required.
    StepperDriver* driver = nullptr;

    /// Motor steps (including microstepping) per joint unit. Negative inverts direction.
    /// e.g. 200 full steps * 16 microsteps / 72 mm per rev (GT2 belt, 36-tooth pulley) = 44.44 steps/mm
    float steps_per_unit = 1.0f;

    float max_velocity = 10.0f;       ///< units/s, hard clamp applied to everything
    float max_acceleration = 100.0f;  ///< units/s^2, hard clamp applied to everything

    // Soft limits are only enforced once the joint is homed (or its position was set).
    bool soft_limits = false;     ///< clamp setpoints to [min_position, max_position] once homed (or position set)
    float min_position = 0.0f;    ///< lower soft limit (units); keep it inside the min switch
    float max_position = 0.0f;    ///< upper soft limit (units); keep it inside the max switch

    // Optional hard limit switches. A pressed switch blocks motion toward it; moving into it
    // while Running/Stopping/Homing raises a LimitSwitch alarm. Motion away is always allowed.
    DigitalInput* min_switch = nullptr;  ///< switch at the negative end, or nullptr. A pressed switch blocks motion toward it; moving into it while Running, Stopping or Homing raises a LimitSwitch alarm
    DigitalInput* max_switch = nullptr;  ///< switch at the positive end, or nullptr

    HomingConfig homing;          ///< homing settings (disabled by default)

    /// If true, setpoint streams are rejected until this joint is homed or SET_POSITION'd.
    bool requires_homing = false;

    /// The first setpoint of a stream must be within this distance of the current position,
    /// otherwise the stream is rejected (protects against streaming in the wrong frame).
    float max_start_error = 1.0f;
};

/// Controller-wide timing and behaviour. The defaults are a good start.
struct ControllerConfig {
    /// Step generator tick. Each step pulse is high for one tick, so the maximum step rate
    /// per joint is 1 / (2 * step_period_us) -> 20 kHz at the default 25 us.
    uint32_t step_period_us = 25;

    /// Servo / interpolation / limit-switch loop period.
    uint32_t servo_period_us = 1000;

    /// Time between consecutive streamed setpoints (host must stream at this rate).
    /// Can be changed at runtime with SET_STREAM_PERIOD while Idle or Disabled.
    uint32_t stream_period_us = 10000;

    /// Setpoints buffered before playback starts. Absorbs USB / host jitter at the cost of
    /// latency (= prefill * stream_period).
    uint8_t stream_prefill = 3;

    /// If the buffer stays empty this long while Running, decelerate to a stop.
    uint32_t watchdog_timeout_us = 100000;

    /// Position-error correction gain (1/s) on top of the velocity feed-forward.
    float position_gain = 50.0f;

    /// How often the host link sends STATUS frames.
    uint32_t status_period_us = 20000;

    /// Consecutive identical servo-cycle samples needed to change a switch's state.
    uint8_t switch_debounce = 3;

    /// Steppers can be moved by hand when de-energised, so by default disabling forgets
    /// the homed state.
    bool clear_homed_on_disable = true;
};

}  // namespace kiichigo
