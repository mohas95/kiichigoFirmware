#pragma once
// Shared enums and plain data types used by every layer of the library.
// Nothing in this file depends on the Pico SDK.

#include <cstdint>

namespace kiichigo {

// Upper bound on joints per controller. Joint masks in the protocol are 8 bits wide.
inline constexpr uint8_t kMaxJoints = 8;

// Controller state machine. See README "State machine".
enum class State : uint8_t {
    Disabled = 0,  // drivers de-energised, no motion accepted
    Idle     = 1,  // energised, holding position, waiting for setpoints / commands
    Homing   = 2,  // running the homing sequence on one or more joints
    Running  = 3,  // playing back streamed setpoints
    Stopping = 4,  // decelerating to rest (STOP, watchdog), then -> Idle
    Alarm    = 5,  // motion halted by a fault; needs CLEAR_ALARM
};

enum class AlarmCode : uint8_t {
    None         = 0,
    LimitSwitch  = 1,  // moved into an active limit switch
    EStop        = 2,  // ESTOP command
    HomingFailed = 3,  // switch not found within max_travel, or never released
};

// Result codes carried in ACK frames.
enum class Result : uint8_t {
    Ok             = 0,
    BadState       = 1,  // command not allowed in the current state
    NotHomed       = 2,  // joint requires homing first
    BadArgs        = 3,  // malformed / out-of-range arguments
    QueueFull      = 4,  // internal command queue full, retry
    StartTooFar    = 5,  // first setpoint too far from the current position
    UnknownCommand = 6,
    BadFrame       = 7,  // CRC / length error
};

// Asynchronous notifications carried in EVENT frames.
enum class EventCode : uint8_t {
    AlarmRaised      = 1,   // value = AlarmCode, joint = joint involved (or 0xFF)
    HomingJointDone  = 2,   // joint finished homing
    HomingComplete   = 3,   // every requested joint is homed, back to Idle
    StreamStarted    = 4,   // Idle -> Running
    StreamUnderrun   = 5,   // setpoint buffer ran dry, holding last target
    WatchdogStop     = 6,   // no setpoints for watchdog_timeout_us, decelerating
    SetpointRejected = 7,   // value = Result explaining why; queued setpoints flushed
    QueueOverflow    = 8,   // setpoint dropped because the buffer was full
    Stopped          = 9,   // Stopping/Running finished, now Idle
    SoftLimitClamped = 10,  // a setpoint was clamped to the joint's soft limits
};

inline constexpr uint8_t kNoJoint = 0xFF;

// One streamed sample: an absolute target position for every joint (joint units).
struct Setpoint {
    uint16_t seq = 0;
    float position[kMaxJoints] = {};
};

// A request from the host side (core 0) to the motion side (core 1).
struct Command {
    uint8_t type = 0;            // protocol message id (msg::*)
    uint8_t mask = 0;            // joint mask (HOME, SET_POSITION)
    uint32_t arg = 0;            // generic integer argument
    float values[kMaxJoints] = {};
};

// A message from the motion side back to the host side.
struct Event {
    enum class Kind : uint8_t { Ack = 0, Notify = 1 };
    Kind kind = Kind::Notify;
    uint8_t code = 0;            // Ack: command message id; Notify: EventCode
    uint8_t result = 0;          // Ack: Result
    uint8_t joint = kNoJoint;
    float value = 0.0f;
};

// Snapshot of the controller, published every servo cycle.
struct Status {
    uint32_t time_us = 0;
    State state = State::Disabled;
    AlarmCode alarm = AlarmCode::None;
    uint16_t flags = 0;          // see StatusFlag
    uint16_t last_seq = 0;       // seq of the newest setpoint taken from the buffer
    uint8_t queue_level = 0;     // setpoints waiting in the buffer
    uint8_t enabled = 0;
    uint8_t homed_mask = 0;
    uint8_t min_switch_mask = 0; // debounced switch states
    uint8_t max_switch_mask = 0;
    float position[kMaxJoints] = {};  // measured (step-counted) position, joint units
    float velocity[kMaxJoints] = {};  // commanded velocity, joint units / s
};

namespace StatusFlag {
inline constexpr uint16_t Underrun     = 1u << 0;  // currently starved of setpoints
inline constexpr uint16_t Draining     = 1u << 1;  // STOP(drain) pending
inline constexpr uint16_t LimitBlocked = 1u << 2;  // a switch is blocking motion
}  // namespace StatusFlag

}  // namespace kiichigo
