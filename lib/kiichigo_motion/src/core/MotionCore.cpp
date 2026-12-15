#include "kiichigo/core/MotionCore.h"

#include <cmath>

#include "kiichigo/core/Platform.h"
#include "kiichigo/core/Protocol.h"

namespace kiichigo {

namespace {
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline bool bit(uint8_t mask, uint8_t i) { return (mask >> i) & 1u; }
// Fraction of max_acceleration used when braking onto a position target, leaving headroom
// for the discrete-time controller.
constexpr float kBrakeAccelFraction = 0.8f;
// Settling: once a joint holding a fixed target (no feed-forward) is within this many steps
// of it and moving slower than kSettleRateSteps, its velocity is set to exactly zero.
constexpr float kSettleSteps = 0.5f;
constexpr float kSettleRateSteps = 1.0f;  // steps per second

// Tangent at a setpoint for monotone cubic interpolation (Fritsch-Carlson): zero at a local
// extremum or when either neighbouring segment is flat, otherwise the average of the two slopes
// limited to 3x the smaller one. Guarantees the curve never overshoots between setpoints.
inline float monotone_tangent(float slope_in, float slope_out) {
    if (slope_in * slope_out <= 0.0f) return 0.0f;
    const float avg = 0.5f * (slope_in + slope_out);
    const float lim = 3.0f * std::fmin(std::fabs(slope_in), std::fabs(slope_out));
    return std::fabs(avg) <= lim ? avg : (avg > 0.0f ? lim : -lim);
}
}  // namespace

MotionCore::MotionCore(const ControllerConfig& config, const JointConfig* joints, uint8_t joint_count)
    : config_(config),
      joint_count_(joint_count > kMaxJoints ? kMaxJoints : joint_count),
      stream_period_us_(config.stream_period_us) {
    for (uint8_t i = 0; i < joint_count_; ++i) joints_[i] = joints[i];
}

const char* MotionCore::begin() {
    const ControllerConfig& c = config_;
    if (joint_count_ == 0) return "no joints configured";
    if (c.step_period_us < 5) return "step_period_us must be >= 5";
    if (c.servo_period_us < c.step_period_us) return "servo_period_us must be >= step_period_us";
    if (c.stream_period_us < c.servo_period_us) return "stream_period_us must be >= servo_period_us";
    if (c.stream_prefill < 1 || c.stream_prefill >= kSetpointQueueSize) return "stream_prefill out of range";
    if (c.watchdog_timeout_us < c.servo_period_us) return "watchdog_timeout_us too small";
    if (!(c.position_gain > 0.0f)) return "position_gain must be > 0";
    if (c.switch_debounce < 1) return "switch_debounce must be >= 1";

    for (uint8_t i = 0; i < joint_count_; ++i) {
        const JointConfig& j = joints_[i];
        if (!j.driver) return "joint has no driver";
        if (!(std::fabs(j.steps_per_unit) > 0.0f)) return "steps_per_unit must be non-zero";
        if (!(j.max_velocity > 0.0f) || !(j.max_acceleration > 0.0f)) return "max_velocity/max_acceleration must be > 0";
        // Step generator emits at most one step every two ticks.
        const float steps_per_tick = j.max_velocity * std::fabs(j.steps_per_unit) * c.step_period_us * 1e-6f;
        if (steps_per_tick > 0.5f) return "max_velocity exceeds the step generator's maximum step rate";
        if (j.soft_limits && !(j.min_position < j.max_position)) return "soft limits: min_position must be < max_position";
        if (j.max_start_error < 0.0f) return "max_start_error must be >= 0";
        if (j.homing.enabled) {
            const HomingConfig& h = j.homing;
            if (h.direction != -1 && h.direction != 1) return "homing.direction must be -1 or +1";
            if ((h.direction < 0 ? j.min_switch : j.max_switch) == nullptr) return "homing needs a switch in the homing direction";
            if (!(h.seek_velocity > 0.0f) || !(h.locate_velocity > 0.0f)) return "homing velocities must be > 0";
            if (h.seek_velocity > j.max_velocity || h.locate_velocity > j.max_velocity) return "homing velocity exceeds max_velocity";
            if (!(h.backoff > 0.0f) || !(h.max_travel > 0.0f)) return "homing backoff/max_travel must be > 0";
        }
    }

    set_drivers_enabled(false);
    for (uint8_t i = 0; i < joint_count_; ++i) {
        step_[i].rate.store(0, std::memory_order_relaxed);
        step_[i].phase.store(kHalfStep, std::memory_order_relaxed);
        js_[i] = JointState{};
    }
    state_ = State::Disabled;
    publish_status();
    return nullptr;
}

// ============================================================================================
// Step generator (interrupt context). Integer only, no allocation, no logging.
// ============================================================================================
KIICHIGO_HOT void MotionCore::step_tick() {
    for (uint8_t i = 0; i < joint_count_; ++i) {
        StepState& s = step_[i];
        StepperDriver* d = joints_[i].driver;

        // A pulse is high for exactly one tick. The DDA still accumulates on this tick; with
        // |rate| < 2^31 an overflow can never happen on two consecutive ticks, so we never
        // need to raise the pin on the tick we lower it.
        if (s.pulse) {
            d->step_low();
            s.pulse = false;
        }

        const int32_t rate = s.rate.load(std::memory_order_relaxed);
        if (rate == 0) continue;
        const bool forward = rate > 0;

        // Direction change: set DIR and wait one tick (DIR setup time) before stepping. Negating
        // the phase mirrors it around the current step, so the sub-step position is unchanged
        // and the next step fires at the half-step boundary in the new direction.
        if (!s.dir_valid || forward != s.dir.load(std::memory_order_relaxed)) {
            d->set_direction(forward);
            s.phase.store(0u - s.phase.load(std::memory_order_relaxed), std::memory_order_relaxed);
            s.dir.store(forward, std::memory_order_relaxed);
            s.dir_valid = true;
            continue;
        }

        const uint32_t inc = forward ? static_cast<uint32_t>(rate)
                                     : static_cast<uint32_t>(-static_cast<int64_t>(rate));
        const uint32_t before = s.phase.load(std::memory_order_relaxed);
        const uint32_t after = before + inc;
        s.phase.store(after, std::memory_order_relaxed);
        if (after < before) {  // wrapped -> one step due
            d->step_high();
            s.pulse = true;
            const int32_t c = s.count.load(std::memory_order_relaxed);
            s.count.store(forward ? c + 1 : c - 1, std::memory_order_relaxed);
        }
    }
}

// ============================================================================================
// Servo loop
// ============================================================================================
float MotionCore::position(uint8_t i) const {
    // Whole steps plus the DDA's progress toward the next one, so the servo sees a smooth
    // position instead of 1-step jumps (which would make the position correction chatter).
    // The step ISR can interrupt this read: retry until count and dir were stable around it.
    const StepState& s = step_[i];
    int32_t count;
    bool dir;
    uint32_t phase;
    for (;;) {
        count = s.count.load(std::memory_order_relaxed);
        dir = s.dir.load(std::memory_order_relaxed);
        phase = s.phase.load(std::memory_order_relaxed);
        if (count == s.count.load(std::memory_order_relaxed) && dir == s.dir.load(std::memory_order_relaxed)) break;
    }
    // phase - half step, as a fraction of a step in [-0.5, 0.5)
    const float frac = static_cast<float>(static_cast<int32_t>(phase - kHalfStep)) * (1.0f / 4294967296.0f);
    const float steps = static_cast<float>(count + js_[i].offset_steps) + (dir ? frac : -frac);
    return steps / joints_[i].steps_per_unit;
}

void MotionCore::set_position(uint8_t i, float pos) {
    // Choose the whole-step offset that puts position(i) closest to pos (within half a step).
    const float current_steps = position(i) * joints_[i].steps_per_unit - static_cast<float>(js_[i].offset_steps);
    js_[i].offset_steps = static_cast<int32_t>(std::lround(pos * joints_[i].steps_per_unit - current_steps));
}

float MotionCore::soft_clamp(uint8_t i, float pos) const {
    const JointConfig& j = joints_[i];
    return (j.soft_limits && js_[i].homed) ? clampf(pos, j.min_position, j.max_position) : pos;
}

void MotionCore::write_rate(uint8_t i) {
    const float steps_per_tick =
        js_[i].v_cmd * joints_[i].steps_per_unit * static_cast<float>(config_.step_period_us) * 1e-6f;
    float q = steps_per_tick * 4294967296.0f;
    q = clampf(q, -2147483647.0f, 2147483647.0f);
    step_[i].rate.store(static_cast<int32_t>(q), std::memory_order_relaxed);
}

void MotionCore::set_drivers_enabled(bool on) {
    for (uint8_t i = 0; i < joint_count_; ++i) joints_[i].driver->set_enabled(on);
}

void MotionCore::servo_update(uint64_t now_us) {
    now_us_ = now_us;
    const float dt = static_cast<float>(config_.servo_period_us) * 1e-6f;

    Command cmd;
    while (commands_.pop(cmd)) handle_command(cmd);

    update_switches();

    float p_act[kMaxJoints], p_des[kMaxJoints], v_ff[kMaxJoints], v_tgt[kMaxJoints];
    Mode mode[kMaxJoints];
    for (uint8_t i = 0; i < joint_count_; ++i) {
        p_act[i] = position(i);
        p_des[i] = js_[i].hold;
        v_ff[i] = 0.0f;
        v_tgt[i] = 0.0f;
        mode[i] = Mode::Track;
    }

    // Setpoints are only accepted while Idle (to start a stream) or Running. In every other
    // state they are discarded, and the host is told once per episode.
    if (state_ == State::Idle || state_ == State::Running) {
        drop_reported_ = false;
    } else if (!setpoints_.empty()) {
        setpoints_.clear();
        if (!drop_reported_) {
            drop_reported_ = true;
            notify(EventCode::SetpointRejected, kNoJoint, static_cast<float>(Result::BadState));
        }
    }

    switch (state_) {
        case State::Disabled:
        case State::Alarm:
            for (uint8_t i = 0; i < joint_count_; ++i) mode[i] = Mode::Halt;
            break;
        case State::Idle:
            try_start_stream(p_act, mode, p_des, v_ff);
            break;
        case State::Running:
            run_playback(mode, p_des, v_ff);
            break;
        case State::Stopping:
            for (uint8_t i = 0; i < joint_count_; ++i) mode[i] = Mode::Velocity;
            break;
        case State::Homing:
            run_homing(p_act, mode, p_des, v_ff, v_tgt);
            break;
    }

    // ---- per-joint velocity shaping ----
    limit_blocked_ = false;
    for (uint8_t i = 0; i < joint_count_ && state_ != State::Alarm; ++i) {
        const JointConfig& j = joints_[i];
        JointState& s = js_[i];

        if (mode[i] == Mode::Halt) {
            s.v_cmd = 0.0f;
            continue;
        }

        float v;
        if (mode[i] == Mode::Track) {
            const float e = p_des[i] - p_act[i];
            const float ae = std::fabs(e);
            float corr = std::fmin(config_.position_gain * ae,
                                   std::sqrt(2.0f * kBrakeAccelFraction * j.max_acceleration * ae));
            if (e < 0.0f) corr = -corr;
            v = v_ff[i] + corr;
            // Settle: holding a fixed target, close to it and nearly stopped -> stop exactly.
            const float spu = std::fabs(j.steps_per_unit);
            if (v_ff[i] == 0.0f && ae * spu < kSettleSteps && std::fabs(v) * spu < kSettleRateSteps &&
                std::fabs(s.v_cmd) * spu < kSettleRateSteps) {
                v = 0.0f;
                s.v_cmd = 0.0f;
            }
        } else {
            v = v_tgt[i];
        }

        v = clampf(v, -j.max_velocity, j.max_velocity);

        // Soft limits: never command a velocity we cannot brake from before the limit.
        if (j.soft_limits && s.homed) {
            if (v > 0.0f) v = std::fmin(v, std::sqrt(2.0f * j.max_acceleration * std::fmax(j.max_position - p_act[i], 0.0f)));
            if (v < 0.0f) v = std::fmax(v, -std::sqrt(2.0f * j.max_acceleration * std::fmax(p_act[i] - j.min_position, 0.0f)));
        }

        // Hard limit switches. While a joint is homing, its homing switch is handled by
        // the homing sequence instead.
        const bool homing_this = state_ == State::Homing && bit(homing_mask_, i) &&
                                 s.phase != HomePhase::Done;
        const bool ignore_min = homing_this && j.homing.direction < 0;
        const bool ignore_max = homing_this && j.homing.direction > 0;
        const bool into_min = j.min_switch && s.min_on && !ignore_min && (v < 0.0f || s.v_cmd < 0.0f);
        const bool into_max = j.max_switch && s.max_on && !ignore_max && (v > 0.0f || s.v_cmd > 0.0f);
        if (into_min || into_max) {
            limit_blocked_ = true;
            if (state_ == State::Running || state_ == State::Stopping || homing_this) {
                enter_alarm(AlarmCode::LimitSwitch, i);  // halts every joint
                break;
            }
            s.v_cmd = 0.0f;  // Idle / homing bystander: just refuse to move into the switch
            continue;
        }

        // Acceleration limit.
        const float dv_max = j.max_acceleration * dt;
        s.v_cmd += clampf(v - s.v_cmd, -dv_max, dv_max);
    }

    for (uint8_t i = 0; i < joint_count_; ++i) {
        if (state_ == State::Alarm || state_ == State::Disabled) js_[i].v_cmd = 0.0f;
        write_rate(i);
    }

    if (state_ == State::Stopping) {
        bool all_stopped = true;
        for (uint8_t i = 0; i < joint_count_; ++i) all_stopped &= (js_[i].v_cmd == 0.0f);
        if (all_stopped) {
            enter_idle();
            notify(EventCode::Stopped);
        }
    }

    publish_status();
}

void MotionCore::update_switches() {
    const uint8_t debounce = config_.switch_debounce;
    auto filter = [debounce](DigitalInput* in, bool& on, uint8_t& cnt) {
        if (!in) return;
        const bool raw = in->read();
        if (raw == on) {
            cnt = 0;
        } else if (++cnt >= debounce) {
            on = raw;
            cnt = 0;
        }
    };
    for (uint8_t i = 0; i < joint_count_; ++i) {
        filter(joints_[i].min_switch, js_[i].min_on, js_[i].min_cnt);
        filter(joints_[i].max_switch, js_[i].max_on, js_[i].max_cnt);
    }
}

// ============================================================================================
// Setpoint streaming
// ============================================================================================
Setpoint MotionCore::sanitize(const Setpoint& sp) {
    Setpoint out = sp;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        const float c = soft_clamp(i, sp.position[i]);
        if (c != sp.position[i]) {
            out.position[i] = c;
            if (!js_[i].clamp_reported) {
                js_[i].clamp_reported = true;
                notify(EventCode::SoftLimitClamped, i, sp.position[i]);
            }
        }
    }
    return out;
}

void MotionCore::try_start_stream(const float* p_act, Mode* mode, float* p_des, float* v_ff) {
    const Setpoint* first = setpoints_.peek();
    if (!first) {
        waiting_prefill_ = false;
        return;
    }
    if (!waiting_prefill_) {
        waiting_prefill_ = true;
        wait_start_us_ = now_us_;
    }
    const uint32_t period = stream_period_us_.load(std::memory_order_relaxed);
    const bool ready = setpoints_.size() >= config_.stream_prefill || draining_ ||
                       (now_us_ - wait_start_us_) >= uint64_t(period) * config_.stream_prefill;
    if (!ready) return;
    waiting_prefill_ = false;

    auto reject = [this](Result why, uint8_t joint) {
        setpoints_.clear();
        draining_ = false;
        notify(EventCode::SetpointRejected, joint, static_cast<float>(why));
    };
    for (uint8_t i = 0; i < joint_count_; ++i) {
        if (joints_[i].requires_homing && !js_[i].homed) return reject(Result::NotHomed, i);
    }
    for (uint8_t i = 0; i < joint_count_; ++i) {
        float target = first->position[i];
        const JointConfig& j = joints_[i];
        if (j.soft_limits && js_[i].homed) target = clampf(target, j.min_position, j.max_position);
        if (std::fabs(target - p_act[i]) > j.max_start_error) return reject(Result::StartTooFar, i);
    }

    // Start: the first segment runs from the current hold position (at rest) to the first setpoint.
    for (uint8_t i = 0; i < joint_count_; ++i) {
        seg_to_.position[i] = js_[i].hold;
        u_to_[i] = 0.0f;
        js_[i].clamp_reported = false;
    }
    seg_from_ = seg_to_;
    seg_t_ = static_cast<float>(period) * 1e-6f;  // forces an immediate pop below
    underrun_ = false;
    underrun_us_ = 0;
    state_ = State::Running;
    notify(EventCode::StreamStarted, kNoJoint, static_cast<float>(first->seq));
    run_playback(mode, p_des, v_ff);
}

void MotionCore::run_playback(Mode* mode, float* p_des, float* v_ff) {
    const float period = static_cast<float>(stream_period_us_.load(std::memory_order_relaxed)) * 1e-6f;
    const float dt = static_cast<float>(config_.servo_period_us) * 1e-6f;

    seg_t_ += dt;
    while (seg_t_ >= period) {
        Setpoint sp;
        if (setpoints_.pop(sp)) {
            begin_segment(sanitize(sp));
            last_seq_ = sp.seq;
            seg_t_ -= period;
            underrun_ = false;
            underrun_us_ = 0;
            continue;
        }
        // Buffer empty at a segment boundary: hold the last setpoint.
        seg_from_ = seg_to_;
        for (uint8_t i = 0; i < joint_count_; ++i) u_from_[i] = u_to_[i] = 0.0f;
        seg_t_ = period;
        if (draining_) {
            // STOP(drain): the stream finished cleanly; settle on the final setpoint.
            draining_ = false;
            for (uint8_t i = 0; i < joint_count_; ++i) {
                js_[i].hold = seg_to_.position[i];
                p_des[i] = js_[i].hold;
                v_ff[i] = 0.0f;
                mode[i] = Mode::Track;
            }
            state_ = State::Idle;
            notify(EventCode::Stopped);
            return;
        }
        if (!underrun_) {
            underrun_ = true;
            notify(EventCode::StreamUnderrun, kNoJoint, static_cast<float>(last_seq_));
        }
        break;
    }

    if (underrun_) {
        underrun_us_ += config_.servo_period_us;
        if (underrun_us_ >= config_.watchdog_timeout_us) {
            notify(EventCode::WatchdogStop);
            enter_stopping();
            for (uint8_t i = 0; i < joint_count_; ++i) mode[i] = Mode::Velocity;
            return;
        }
    }

    // Cubic Hermite between the segment's end points with the tangents fixed in
    // begin_segment(): position and velocity are continuous from one segment to the next.
    const float t = clampf(seg_t_ / period, 0.0f, 1.0f);
    const float t2 = t * t, t3 = t2 * t;
    const float h01 = -2.0f * t3 + 3.0f * t2, h10 = t3 - 2.0f * t2 + t, h11 = t3 - t2;  // basis
    const float d01 = -6.0f * t2 + 6.0f * t, d10 = 3.0f * t2 - 4.0f * t + 1.0f, d11 = 3.0f * t2 - 2.0f * t;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        const float a = seg_from_.position[i];
        const float delta = seg_to_.position[i] - a;
        const float u1 = u_from_[i] * period, u2 = u_to_[i] * period;  // tangents in units/segment
        p_des[i] = a + h01 * delta + h10 * u1 + h11 * u2;
        v_ff[i] = underrun_ ? 0.0f : (d01 * delta + d10 * u1 + d11 * u2) / period;
        mode[i] = Mode::Track;
    }
}

void MotionCore::begin_segment(const Setpoint& sp) {
    // New segment seg_from_ -> sp. Its start velocity is the previous segment's end velocity
    // (continuity); its end velocity comes from the slopes either side of sp, using the next
    // queued setpoint if one is there (none: plan to arrive at rest). Fixing both now means
    // late-arriving setpoints can't change a segment while it is being played.
    const float period = static_cast<float>(stream_period_us_.load(std::memory_order_relaxed)) * 1e-6f;
    const Setpoint* next = setpoints_.peek();
    seg_from_ = seg_to_;
    seg_to_ = sp;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        u_from_[i] = u_to_[i];
        const float slope_in = (seg_to_.position[i] - seg_from_.position[i]) / period;
        const float slope_out = next ? (soft_clamp(i, next->position[i]) - seg_to_.position[i]) / period : 0.0f;
        u_to_[i] = monotone_tangent(slope_in, slope_out);
    }
}

// ============================================================================================
// Homing
// ============================================================================================
void MotionCore::run_homing(const float* p_act, Mode* mode, float* p_des, float* v_ff, float* v_tgt) {
    bool all_done = true;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        mode[i] = Mode::Track;
        p_des[i] = js_[i].hold;
        v_ff[i] = 0.0f;
        if (!bit(homing_mask_, i)) continue;

        const JointConfig& j = joints_[i];
        const HomingConfig& h = j.homing;
        JointState& s = js_[i];
        const float d = static_cast<float>(h.direction);
        const bool on = h.direction < 0 ? s.min_on : s.max_on;
        const float travelled = std::fabs(p_act[i] - s.phase_ref);

        switch (s.phase) {
            case HomePhase::SeekFast:
                if (on) {
                    s.phase = HomePhase::DecelFast;
                } else if (travelled > h.max_travel) {
                    return home_fail(i);
                } else {
                    mode[i] = Mode::Velocity;
                    v_tgt[i] = d * h.seek_velocity;
                    break;
                }
                [[fallthrough]];
            case HomePhase::DecelFast:
                mode[i] = Mode::Velocity;
                v_tgt[i] = 0.0f;
                if (s.v_cmd == 0.0f) {
                    s.phase = HomePhase::BackOff;
                    s.phase_ref = p_act[i];
                }
                break;
            case HomePhase::BackOff:  // move away until the switch releases
                if (!on) {
                    s.phase = HomePhase::BackOffClear;
                    s.phase_ref = p_act[i];
                } else if (travelled > h.max_travel) {
                    return home_fail(i);
                }
                mode[i] = Mode::Velocity;
                v_tgt[i] = -d * h.seek_velocity;
                break;
            case HomePhase::BackOffClear:  // then keep going for `backoff`
                mode[i] = Mode::Velocity;
                v_tgt[i] = -d * h.seek_velocity;
                if (travelled >= h.backoff) {
                    s.phase = HomePhase::DecelBack;
                    v_tgt[i] = 0.0f;
                }
                break;
            case HomePhase::DecelBack:
                mode[i] = Mode::Velocity;
                v_tgt[i] = 0.0f;
                if (s.v_cmd == 0.0f) {
                    s.phase = HomePhase::Locate;
                    s.phase_ref = p_act[i];
                }
                break;
            case HomePhase::Locate:  // slow approach; latch position at the trigger point
                if (on) {
                    set_position(i, h.home_position);
                    s.hold = h.home_position - d * h.backoff;
                    s.phase = HomePhase::MoveOff;
                    p_des[i] = s.hold;  // Track mode decelerates and reverses smoothly
                } else if (travelled > h.backoff + h.max_travel) {
                    return home_fail(i);
                } else {
                    mode[i] = Mode::Velocity;
                    v_tgt[i] = d * h.locate_velocity;
                }
                break;
            case HomePhase::MoveOff:
                p_des[i] = s.hold;
                if (std::fabs(p_act[i] - s.hold) * std::fabs(j.steps_per_unit) < 1.0f && s.v_cmd == 0.0f) {
                    s.phase = HomePhase::Done;
                    s.homed = true;
                    notify(EventCode::HomingJointDone, i, s.hold);
                }
                break;
            case HomePhase::Done:
            case HomePhase::None:
                break;
        }
        if (s.phase != HomePhase::Done) all_done = false;
    }

    if (all_done) {
        homing_mask_ = 0;
        state_ = State::Idle;
        notify(EventCode::HomingComplete);
    }
}

void MotionCore::home_fail(uint8_t joint) { enter_alarm(AlarmCode::HomingFailed, joint); }

// ============================================================================================
// State transitions
// ============================================================================================
void MotionCore::enter_idle() {
    for (uint8_t i = 0; i < joint_count_; ++i) {
        js_[i].hold = position(i);
        js_[i].phase = HomePhase::None;
    }
    homing_mask_ = 0;
    draining_ = false;
    waiting_prefill_ = false;
    state_ = State::Idle;
}

void MotionCore::enter_stopping() {
    setpoints_.clear();
    draining_ = false;
    underrun_ = false;
    waiting_prefill_ = false;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        if (js_[i].phase != HomePhase::None && js_[i].phase != HomePhase::Done) js_[i].homed = false;
        js_[i].phase = HomePhase::None;
    }
    homing_mask_ = 0;
    state_ = State::Stopping;
}

void MotionCore::enter_alarm(AlarmCode code, uint8_t joint) {
    if (state_ == State::Alarm) return;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        // An abrupt stop from speed may lose steps: the position can no longer be trusted.
        if (js_[i].v_cmd != 0.0f) js_[i].homed = false;
        if (js_[i].phase != HomePhase::None && js_[i].phase != HomePhase::Done) js_[i].homed = false;
        js_[i].v_cmd = 0.0f;
        js_[i].phase = HomePhase::None;
        write_rate(i);
    }
    setpoints_.clear();
    draining_ = false;
    underrun_ = false;
    waiting_prefill_ = false;
    homing_mask_ = 0;
    alarm_ = code;
    state_ = State::Alarm;
    notify(EventCode::AlarmRaised, joint, static_cast<float>(code));
}

// ============================================================================================
// Commands (executed on the motion side so that state checks are race-free)
// ============================================================================================
void MotionCore::handle_command(const Command& c) {
    const bool moving = state_ == State::Running || state_ == State::Homing || state_ == State::Stopping;
    const uint8_t all_joints = static_cast<uint8_t>((1u << joint_count_) - 1u);

    switch (c.type) {
        case msg::Enable: {
            const bool on = c.arg != 0;
            if (on) {
                if (!enabled_) {
                    set_drivers_enabled(true);
                    enabled_ = true;
                }
                if (state_ == State::Disabled) enter_idle();
                return ack(c.type, Result::Ok);
            }
            if (moving) return ack(c.type, Result::BadState);
            set_drivers_enabled(false);
            enabled_ = false;
            if (config_.clear_homed_on_disable) {
                for (uint8_t i = 0; i < joint_count_; ++i) js_[i].homed = false;
            }
            if (state_ == State::Idle) state_ = State::Disabled;
            setpoints_.clear();
            return ack(c.type, Result::Ok);
        }

        case msg::Home: {
            if (state_ != State::Idle) return ack(c.type, Result::BadState);
            uint8_t mask = c.mask;
            if (mask == 0) {
                for (uint8_t i = 0; i < joint_count_; ++i)
                    if (joints_[i].homing.enabled) mask |= uint8_t(1u << i);
            }
            if (mask == 0 || (mask & ~all_joints)) return ack(c.type, Result::BadArgs);
            for (uint8_t i = 0; i < joint_count_; ++i)
                if (bit(mask, i) && !joints_[i].homing.enabled) return ack(c.type, Result::BadArgs);
            setpoints_.clear();
            for (uint8_t i = 0; i < joint_count_; ++i) {
                if (!bit(mask, i)) continue;
                js_[i].homed = false;
                js_[i].phase = HomePhase::SeekFast;
                js_[i].phase_ref = position(i);
            }
            homing_mask_ = mask;
            state_ = State::Homing;
            return ack(c.type, Result::Ok);
        }

        case msg::SetPosition: {
            if (state_ != State::Idle && state_ != State::Disabled) return ack(c.type, Result::BadState);
            if (c.mask == 0 || (c.mask & ~all_joints)) return ack(c.type, Result::BadArgs);
            for (uint8_t i = 0; i < joint_count_; ++i) {
                if (!bit(c.mask, i)) continue;
                set_position(i, c.values[i]);
                js_[i].hold = c.values[i];
                js_[i].homed = true;
            }
            return ack(c.type, Result::Ok);
        }

        case msg::Stop: {
            const bool drain = c.arg != 0;
            if (state_ == State::Running) {
                if (drain) draining_ = true;
                else enter_stopping();
            } else if (state_ == State::Homing) {
                enter_stopping();
            } else if (state_ == State::Idle) {
                if (drain && !setpoints_.empty()) draining_ = true;  // short move: start now
                else setpoints_.clear();
            }
            return ack(c.type, Result::Ok);
        }

        case msg::EStop:
            enter_alarm(AlarmCode::EStop, kNoJoint);
            return ack(c.type, Result::Ok);

        case msg::ClearAlarm:
            if (state_ == State::Alarm) {
                alarm_ = AlarmCode::None;
                if (enabled_) {
                    enter_idle();
                } else {
                    for (uint8_t i = 0; i < joint_count_; ++i) js_[i].hold = position(i);
                    state_ = State::Disabled;
                }
            }
            return ack(c.type, Result::Ok);

        case msg::SetStreamPeriod:
            if (state_ != State::Idle && state_ != State::Disabled) return ack(c.type, Result::BadState);
            if (c.arg < config_.servo_period_us || c.arg > 1000000u) return ack(c.type, Result::BadArgs);
            stream_period_us_.store(c.arg, std::memory_order_relaxed);
            return ack(c.type, Result::Ok);

        default:
            return ack(c.type, Result::UnknownCommand);
    }
}

// ============================================================================================
// Host side
// ============================================================================================
bool MotionCore::push_setpoint(const Setpoint& sp) { return setpoints_.push(sp); }
bool MotionCore::push_command(const Command& cmd) { return commands_.push(cmd); }
bool MotionCore::pop_event(Event& ev) { return events_.pop(ev); }

void MotionCore::notify(EventCode code, uint8_t joint, float value) {
    Event e;
    e.kind = Event::Kind::Notify;
    e.code = static_cast<uint8_t>(code);
    e.joint = joint;
    e.value = value;
    events_.push(e);  // dropped if the host side is not draining events
}

void MotionCore::ack(uint8_t command, Result r) {
    Event e;
    e.kind = Event::Kind::Ack;
    e.code = command;
    e.result = static_cast<uint8_t>(r);
    events_.push(e);
}

void MotionCore::publish_status() {
    // Seqlock writer: odd sequence = write in progress.
    const uint32_t seq = status_seq_.load(std::memory_order_relaxed);
    status_seq_.store(seq + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);

    Status& s = status_;
    s.time_us = static_cast<uint32_t>(now_us_);
    s.state = state_;
    s.alarm = alarm_;
    s.flags = static_cast<uint16_t>((underrun_ ? StatusFlag::Underrun : 0) |
                                    (draining_ ? StatusFlag::Draining : 0) |
                                    (limit_blocked_ ? StatusFlag::LimitBlocked : 0));
    s.last_seq = last_seq_;
    s.queue_level = static_cast<uint8_t>(setpoints_.size());
    s.enabled = enabled_ ? 1 : 0;
    s.homed_mask = s.min_switch_mask = s.max_switch_mask = 0;
    for (uint8_t i = 0; i < joint_count_; ++i) {
        if (js_[i].homed) s.homed_mask |= uint8_t(1u << i);
        if (js_[i].min_on) s.min_switch_mask |= uint8_t(1u << i);
        if (js_[i].max_on) s.max_switch_mask |= uint8_t(1u << i);
        s.position[i] = position(i);
        s.velocity[i] = js_[i].v_cmd;
    }

    std::atomic_thread_fence(std::memory_order_release);
    status_seq_.store(seq + 2, std::memory_order_release);
}

void MotionCore::read_status(Status& out) const {
    for (;;) {
        const uint32_t s1 = status_seq_.load(std::memory_order_acquire);
        if (s1 & 1u) continue;
        out = status_;
        std::atomic_thread_fence(std::memory_order_acquire);
        const uint32_t s2 = status_seq_.load(std::memory_order_relaxed);
        if (s1 == s2) return;
    }
}

}  // namespace kiichigo
