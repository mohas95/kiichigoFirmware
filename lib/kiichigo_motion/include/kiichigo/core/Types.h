#pragma once
/// @file
/// @brief Shared enums and plain data types used by every layer of the library.
///
/// Nothing in this file depends on the Pico SDK.

#include <cstdint>

namespace kiichigo {

/// Upper bound on joints per controller. Joint masks in the protocol are 8 bits wide.
inline constexpr uint8_t kMaxJoints = 8;

/// Controller state machine. See the "States, limits and homing" concept page.
enum class State : uint8_t {
    Disabled = 0,  ///< drivers de-energised, no motion accepted
    Idle     = 1,  ///< energised, holding position, waiting for setpoints / commands
    Homing   = 2,  ///< running the homing sequence on one or more joints
    Running  = 3,  ///< playing back streamed setpoints
    Stopping = 4,  ///< decelerating to rest (STOP, watchdog), then -> Idle
    Alarm    = 5,  ///< motion halted by a fault; needs CLEAR_ALARM
};

/// Why the controller entered State::Alarm. Reported in Status::alarm and EventCode::AlarmRaised.
enum class AlarmCode : uint8_t {
    None         = 0,  ///< no alarm
    LimitSwitch  = 1,  ///< moved into an active limit switch
    EStop        = 2,  ///< ESTOP command
    HomingFailed = 3,  ///< switch not found within max_travel, or never released
};

/// Result codes carried in ACK frames.
enum class Result : uint8_t {
    Ok             = 0,  ///< command accepted
    BadState       = 1,  ///< command not allowed in the current state
    NotHomed       = 2,  ///< joint requires homing first
    BadArgs        = 3,  ///< malformed / out-of-range arguments
    QueueFull      = 4,  ///< internal command queue full, retry
    StartTooFar    = 5,  ///< first setpoint too far from the current position
    UnknownCommand = 6,  ///< message id not recognised
    BadFrame       = 7,  ///< CRC / length error
};

/// Asynchronous notifications carried in EVENT frames.
enum class EventCode : uint8_t {
    AlarmRaised      = 1,   ///< value = AlarmCode, joint = joint involved (or 0xFF)
    HomingJointDone  = 2,   ///< joint finished homing
    HomingComplete   = 3,   ///< every requested joint is homed, back to Idle
    StreamStarted    = 4,   ///< Idle -> Running
    StreamUnderrun   = 5,   ///< setpoint buffer ran dry, holding last target
    WatchdogStop     = 6,   ///< no setpoints for watchdog_timeout_us, decelerating
    SetpointRejected = 7,   ///< value = Result explaining why; queued setpoints flushed
    QueueOverflow    = 8,   ///< setpoint dropped because the buffer was full
    Stopped          = 9,   ///< Stopping/Running finished, now Idle
    SoftLimitClamped = 10,  ///< a setpoint was clamped to the joint's soft limits
};

/// Joint index meaning "no particular joint" in events.
inline constexpr uint8_t kNoJoint = 0xFF;

/// One streamed sample: an absolute target position for every joint (joint units).
struct Setpoint {
    uint16_t seq = 0;                 ///< sequence number, echoed back in Status::last_seq
    float position[kMaxJoints] = {};  ///< absolute target per joint, joint units
};

/// A request from the host side (core 0) to the motion side (core 1). Built by HostLink from
/// a host message; see MotionCore::push_command().
struct Command {
    uint8_t type = 0;            ///< protocol message id (msg::*)
    uint8_t mask = 0;            ///< joint mask (HOME, SET_POSITION)
    uint32_t arg = 0;            ///< generic integer argument
    float values[kMaxJoints] = {};  ///< per-joint values (SET_POSITION)
};

/// A message from the motion side back to the host side: an ACK for a command, or an
/// asynchronous notification. See MotionCore::pop_event().
struct Event {
    /// Whether this is a command acknowledgement or a notification.
    enum class Kind : uint8_t { Ack = 0, Notify = 1 };
    Kind kind = Kind::Notify;    ///< Ack or Notify
    uint8_t code = 0;            ///< Ack: command message id; Notify: EventCode
    uint8_t result = 0;          ///< Ack: Result
    uint8_t joint = kNoJoint;    ///< joint involved, or kNoJoint
    float value = 0.0f;          ///< event-specific value (see EventCode)
};

/// Snapshot of the controller, published every servo cycle. Read with
/// MotionCore::read_status(); sent to the host as STATUS.
struct Status {
    uint32_t time_us = 0;        ///< controller time of the snapshot (low 32 bits, µs)
    State state = State::Disabled;      ///< current state
    AlarmCode alarm = AlarmCode::None;  ///< cause of the alarm while in State::Alarm
    uint16_t flags = 0;          ///< see StatusFlag
    uint16_t last_seq = 0;       ///< seq of the newest setpoint taken from the buffer
    uint8_t queue_level = 0;     ///< setpoints waiting in the buffer
    uint8_t enabled = 0;         ///< 1 if the drivers are energised
    uint8_t homed_mask = 0;      ///< bit i set: joint i is homed
    uint8_t min_switch_mask = 0; ///< debounced min-switch states, bit per joint
    uint8_t max_switch_mask = 0; ///< debounced max-switch states, bit per joint
    float position[kMaxJoints] = {};  ///< measured (step-counted) position, joint units
    float velocity[kMaxJoints] = {};  ///< commanded velocity, joint units / s
};

/// Bits of Status::flags.
namespace StatusFlag {
inline constexpr uint16_t Underrun     = 1u << 0;  ///< currently starved of setpoints
inline constexpr uint16_t Draining     = 1u << 1;  ///< STOP(drain) pending
inline constexpr uint16_t LimitBlocked = 1u << 2;  ///< a switch is blocking motion
}  // namespace StatusFlag

}  // namespace kiichigo
