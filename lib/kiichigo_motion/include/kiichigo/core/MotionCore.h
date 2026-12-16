#pragma once
/// @file
/// @brief MotionCore: the hardware-independent heart of the library.

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "kiichigo/core/Config.h"
#include "kiichigo/core/SpscQueue.h"
#include "kiichigo/core/Types.h"

namespace kiichigo {

/// The hardware-independent motion controller: step generation, servo loop, stream
/// playback, limits, homing and the state machine.
///
/// It has two sides, meant to run in different execution contexts:
///
/// | Side | Runs on (Pico) | Methods |
/// |---|---|---|
/// | Motion | core 1 | step_tick() from a timer interrupt every ControllerConfig::step_period_us; servo_update() every ControllerConfig::servo_period_us |
/// | Host | core 0, normally through HostLink | push_setpoint(), push_command(), pop_event(), read_status() |
///
/// The sides communicate only through lock-free single-producer/single-consumer queues and a
/// seqlock-protected status snapshot, so each may run on its own core without locks. On the
/// Pico, pico::run() or pico::start_motion_core() drive the motion side for you.
///
/// Nothing here includes Pico SDK headers: the same code runs in the native unit tests and
/// the simulator.
class MotionCore {
public:
    static constexpr size_t kSetpointQueueSize = 64;  ///< setpoint buffer capacity
    static constexpr size_t kCommandQueueSize = 16;   ///< command queue capacity
    static constexpr size_t kEventQueueSize = 32;     ///< event queue capacity

    /// Copies the configuration. `joints` must point to `joint_count` entries
    /// (1..kMaxJoints); the drivers and switches they reference must outlive the MotionCore.
    MotionCore(const ControllerConfig& config, const JointConfig* joints, uint8_t joint_count);

    /// Validates the configuration and puts all drivers in a safe (disabled) state.
    ///
    /// @return nullptr on success, otherwise a human-readable description of the first
    ///         problem found. Call once, before starting step_tick() / servo_update().
    const char* begin();

    // ---------------- motion side ----------------

    /// Step generator tick. Call every ControllerConfig::step_period_us from a timer
    /// interrupt. Integer-only; a few GPIO writes per joint. Motion side only.
    void step_tick();

    /// Servo cycle. Call every ControllerConfig::servo_period_us. Executes commands, reads
    /// switches, interpolates the setpoint stream, applies velocity, acceleration and soft
    /// limits, runs homing, and sets each joint's step rate. Motion side only.
    /// @param now_us monotonic time in microseconds.
    void servo_update(uint64_t now_us);

    // ---------------- host side ----------------

    /// Queues a streamed setpoint. Host side only.
    /// @return false if the buffer is full and the setpoint was dropped.
    bool push_setpoint(const Setpoint& sp);
    /// Queues a command for the next servo cycle. Host side only.
    /// @return false if the command queue is full.
    bool push_command(const Command& cmd);
    /// Takes the next ACK or notification produced by the motion side. Host side only.
    /// @return false if there is none.
    bool pop_event(Event& ev);
    /// Copies a consistent snapshot of the latest servo cycle. Safe from either side.
    void read_status(Status& out) const;

    /// Setpoints currently waiting in the buffer.
    size_t setpoint_queue_level() const { return setpoints_.size(); }
    /// Capacity of the setpoint buffer.
    static constexpr size_t setpoint_queue_capacity() { return kSetpointQueueSize; }
    /// Current stream period (changed at runtime by SET_STREAM_PERIOD).
    uint32_t stream_period_us() const { return stream_period_us_.load(std::memory_order_relaxed); }

    /// Number of configured joints.
    uint8_t joint_count() const { return joint_count_; }
    /// Configuration of joint `i`.
    const JointConfig& joint(uint8_t i) const { return joints_[i]; }
    /// Controller configuration.
    const ControllerConfig& config() const { return config_; }

private:
    enum class HomePhase : uint8_t {
        None, SeekFast, DecelFast, BackOff, BackOffClear, DecelBack, Locate, MoveOff, Done
    };
    enum class Mode : uint8_t { Track, Velocity, Halt };

    // DDA phase value meaning "exactly on a step". Steps fire when the phase wraps, i.e. half
    // a step of travel later, so the physical step count is the commanded position rounded
    // to the nearest step.
    static constexpr uint32_t kHalfStep = 0x80000000u;

    // Written only by step_tick(), except `rate`, which the servo writes. `phase` and `dir` are
    // atomics so the servo can read the sub-step position (see position()).
    struct StepState {
        std::atomic<int32_t> rate{0};          // signed steps/tick scaled by 2^32 (|rate| < 2^31)
        std::atomic<int32_t> count{0};         // whole steps taken
        std::atomic<uint32_t> phase{kHalfStep}; // DDA accumulator: progress toward the next step
        std::atomic<bool> dir{true};
        bool dir_valid = false;
        bool pulse = false;
    };

    // Owned by servo_update().
    struct JointState {
        int32_t offset_steps = 0;       // position = (count + offset) / steps_per_unit
        float v_cmd = 0.0f;             // commanded velocity (units/s)
        float hold = 0.0f;              // target while Idle / not homing
        bool homed = false;
        bool min_on = false, max_on = false;
        uint8_t min_cnt = 0, max_cnt = 0;
        HomePhase phase = HomePhase::None;
        float phase_ref = 0.0f;
        bool clamp_reported = false;
    };

    // Joint position in units: whole steps taken plus the DDA's sub-step progress. The motor is
    // physically on the nearest whole step (within half a step of this value).
    float position(uint8_t i) const;
    void set_position(uint8_t i, float pos);
    float soft_clamp(uint8_t i, float pos) const;
    void begin_segment(const Setpoint& sp);
    void write_rate(uint8_t i);
    void set_drivers_enabled(bool on);

    void handle_command(const Command& c);
    void update_switches();
    void try_start_stream(const float* p_act, Mode* mode, float* p_des, float* v_ff);
    void run_playback(Mode* mode, float* p_des, float* v_ff);
    void run_homing(const float* p_act, Mode* mode, float* p_des, float* v_ff, float* v_tgt);
    Setpoint sanitize(const Setpoint& sp);

    void enter_idle();                  // hold current measured positions
    void enter_stopping();
    void enter_alarm(AlarmCode code, uint8_t joint);
    void home_fail(uint8_t joint);

    void notify(EventCode code, uint8_t joint = kNoJoint, float value = 0.0f);
    void ack(uint8_t command, Result r);
    void publish_status();

    ControllerConfig config_;
    JointConfig joints_[kMaxJoints];
    uint8_t joint_count_;

    StepState step_[kMaxJoints];
    JointState js_[kMaxJoints];

    State state_ = State::Disabled;
    AlarmCode alarm_ = AlarmCode::None;
    bool enabled_ = false;
    uint64_t now_us_ = 0;

    // stream playback
    Setpoint seg_from_, seg_to_;
    float u_from_[kMaxJoints] = {};  // segment start/end velocities (cubic Hermite tangents)
    float u_to_[kMaxJoints] = {};
    float seg_t_ = 0.0f;
    bool underrun_ = false;
    uint32_t underrun_us_ = 0;
    bool draining_ = false;
    bool waiting_prefill_ = false;
    uint64_t wait_start_us_ = 0;
    uint16_t last_seq_ = 0;
    std::atomic<uint32_t> stream_period_us_;

    uint8_t homing_mask_ = 0;
    bool limit_blocked_ = false;
    bool drop_reported_ = false;  // one SETPOINT_REJECTED(BadState) per non-accepting episode

    SpscQueue<Setpoint, kSetpointQueueSize> setpoints_;
    SpscQueue<Command, kCommandQueueSize> commands_;
    SpscQueue<Event, kEventQueueSize> events_;

    std::atomic<uint32_t> status_seq_{0};
    Status status_;
};

}  // namespace kiichigo
