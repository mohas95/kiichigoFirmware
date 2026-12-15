// Native unit tests for the hardware-independent part of kiichigo_motion.
// Build & run:  cmake -S tests -B build-tests && cmake --build build-tests && ./build-tests/kiichigo_tests

#include <cstring>
#include <deque>
#include <string>

#include "kiichigo/core/Framing.h"
#include "kiichigo/core/HostLink.h"
#include "sim.h"

using namespace kiichigo;

// ============================================================================ framing
TEST(crc_known_vector) {
    const char* s = "123456789";
    CHECK(crc16_ccitt(reinterpret_cast<const uint8_t*>(s), 9) == 0x29B1);  // CCITT-FALSE check value
}

TEST(frame_roundtrip_with_zeros) {
    uint32_t rng = 12345;
    for (int trial = 0; trial < 500; ++trial) {
        uint8_t payload[kMaxPayload];
        const size_t n = 1 + (rng % kMaxPayload);
        for (size_t i = 0; i < n; ++i) {
            rng = rng * 1103515245u + 12345u;
            payload[i] = (rng >> 16) % 4 == 0 ? 0 : uint8_t(rng >> 8);
        }
        uint8_t frame[kMaxEncodedFrame];
        const size_t len = encode_frame(payload, n, frame);
        CHECK(len > 0 && frame[len - 1] == 0);
        for (size_t i = 0; i + 1 < len; ++i) CHECK(frame[i] != 0);
        FrameDecoder dec;
        FrameDecoder::Status st = FrameDecoder::Status::None;
        for (size_t i = 0; i < len; ++i) st = dec.push(frame[i]);
        CHECK(st == FrameDecoder::Status::Frame);
        CHECK(dec.payload_len() == n && std::memcmp(dec.payload(), payload, n) == 0);
    }
}

TEST(frame_corruption_detected_and_resync) {
    const uint8_t payload[] = {0x01, 0x00, 0x10, 0x20};
    uint8_t frame[kMaxEncodedFrame];
    const size_t len = encode_frame(payload, sizeof(payload), frame);
    FrameDecoder dec;
    frame[2] ^= 0x40;  // corrupt
    FrameDecoder::Status st = FrameDecoder::Status::None;
    for (size_t i = 0; i < len; ++i) st = dec.push(frame[i]);
    CHECK(st == FrameDecoder::Status::Error);
    frame[2] ^= 0x40;  // next frame is intact
    for (size_t i = 0; i < len; ++i) st = dec.push(frame[i]);
    CHECK(st == FrameDecoder::Status::Frame);
}

TEST(spsc_queue_wraps) {
    SpscQueue<int, 4> q;
    int v = 0;
    for (int round = 0; round < 10; ++round) {
        CHECK(q.push(1) && q.push(2) && q.push(3) && q.push(4));
        CHECK(!q.push(5));
        CHECK(q.size() == 4);
        CHECK(q.pop(v) && v == 1);
        CHECK(*q.peek() == 2);
        q.clear();
        CHECK(q.empty() && !q.pop(v));
    }
}

// ============================================================================ motion
static Sim& two_axis(Sim& sim) {
    sim.joints.push_back(make_joint("x", 100.0f, 50.0f, 500.0f));   // 100 steps/unit
    sim.joints.push_back(make_joint("y", -40.0f, 80.0f, 1000.0f));  // inverted axis
    sim.build();
    return sim;
}

// Stream f(t) at the configured stream period for `duration_us`, then optionally STOP(drain).
static void stream(Sim& sim, const std::function<void(double, float*)>& f, uint64_t duration_us,
                   bool drain = true) {
    const uint64_t t0 = sim.now_us();
    uint64_t next = t0;
    uint16_t seq = 0;
    sim.run_us(duration_us, [&](uint64_t now) {
        if (now < next) return;
        Setpoint sp;
        sp.seq = seq++;
        f((now - t0) * 1e-6, sp.position);
        sim.core->push_setpoint(sp);
        next += sim.core->stream_period_us();
    });
    if (drain) sim.command(msg::Stop, 1);
}

TEST(disabled_until_enabled) {
    Sim sim;
    two_axis(sim);
    CHECK(sim.status().state == State::Disabled);
    CHECK(!sim.drv[0].enabled);
    Setpoint sp;
    sim.core->push_setpoint(sp);
    sim.run_us(50000);
    CHECK(sim.status().state == State::Disabled);
    CHECK(sim.drv[0].pos == 0);
    sim.command(msg::Enable, 1);
    CHECK(sim.last_ack(msg::Enable) == int(Result::Ok));
    CHECK(sim.status().state == State::Idle);
    CHECK(sim.drv[0].enabled && sim.drv[1].enabled);
}

TEST(stream_tracks_trajectory_within_limits) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    // Smooth trajectory well inside the limits: starts at 0 with zero velocity.
    auto traj = [](double t, float* p) {
        p[0] = float(10.0 * (1.0 - std::cos(2.0 * M_PI * 0.5 * t)));  // 0..20, vmax ~31
        p[1] = float(-5.0 * std::sin(2.0 * M_PI * 1.0 * t));          // vmax ~31
    };
    // Max error for each candidate latency 0..80 ms; the controller's true latency is the
    // one with the smallest error, and that error is the tracking quality.
    constexpr int kLags = 81;
    double max_err[kLags][2] = {};
    const uint64_t t0 = sim.now_us();
    uint64_t next = t0;
    uint16_t seq = 0;
    sim.run_us(3000000, [&](uint64_t now) {
        if (now >= next) {
            Setpoint sp;
            sp.seq = seq++;
            traj((now - t0) * 1e-6, sp.position);
            sim.core->push_setpoint(sp);
            next += sim.core->stream_period_us();
        }
        for (int lag = 0; lag < kLags; ++lag) {
            const double t = (now - t0) * 1e-6 - lag * 1e-3;
            if (t < 0.2 || t > 2.8) continue;
            float ref[kMaxJoints];
            traj(t, ref);
            for (int i = 0; i < 2; ++i)
                max_err[lag][i] = std::fmax(max_err[lag][i], std::fabs(sim.physical_units(i) - ref[i]));
        }
    });
    int best = 0;
    for (int lag = 1; lag < kLags; ++lag)
        if (max_err[lag][0] + max_err[lag][1] < max_err[best][0] + max_err[best][1]) best = lag;
    std::printf("    latency %d ms, max tracking error: x %.4f, y %.4f (units)\n", best, max_err[best][0], max_err[best][1]);
    CHECK(max_err[best][0] < 0.05);  // 5 steps
    CHECK(max_err[best][1] < 0.075); // 3 steps
    CHECK(best <= 45);               // prefill 3 x 10 ms + one period + servo delay
    CHECK(sim.has_event(EventCode::StreamStarted));
    CHECK(!sim.has_event(EventCode::StreamUnderrun));
    for (int i = 0; i < 2; ++i) {
        CHECK(sim.max_abs_vel[i] <= sim.joints[i].max_velocity * 1.001f);
        CHECK(sim.max_abs_acc[i] <= sim.joints[i].max_acceleration * 1.01f);
        CHECK(sim.drv[i].timing_errors == 0);
        CHECK(sim.drv[i].min_step_gap >= 2);
    }
    // At rest, the reported position is within half a step of the physical step position.
    sim.command(msg::Stop, 0);
    sim.run_us(500000);
    CHECK_NEAR(sim.status().position[0], sim.physical_units(0), 0.5 / 100.0 + 1e-6);
    CHECK_NEAR(sim.status().position[1], sim.physical_units(1), 0.5 / 40.0 + 1e-6);
}

// Commanded acceleration per servo cycle while streaming a trajectory. Measures how much it
// deviates from its own 10-cycle moving average: the old linear interpolation + whole-step
// feedback produced a 100 Hz bang-bang pattern (motor noise during acceleration).
struct Smoothness { double peak = 0, ripple_rms = 0; };
static Smoothness stream_and_measure(Sim& sim, const std::function<double(double)>& traj, double duration) {
    const size_t first = sim.trace.size();
    const uint64_t t0 = sim.now_us();
    uint64_t next = t0;
    uint16_t seq = 0;
    sim.run_us(uint64_t(duration * 1e6) + 50000, [&](uint64_t now) {
        if (now < next) return;
        Setpoint sp;
        sp.seq = seq++;
        sp.position[0] = float(traj(std::min((now - t0) * 1e-6, duration)));
        sim.core->push_setpoint(sp);
        next += sim.core->stream_period_us();
    });
    std::vector<double> a;
    for (size_t i = first + 1; i < sim.trace.size(); ++i)
        a.push_back((sim.trace[i].velocity[0] - sim.trace[i - 1].velocity[0]) / (sim.cfg.servo_period_us * 1e-6));
    Smoothness r;
    double sum2 = 0;
    int n = 0;
    for (size_t i = 5; i + 5 < a.size(); ++i) {
        double m = 0;
        for (int k = -5; k < 5; ++k) m += a[i + k];
        m /= 10;
        sum2 += (a[i] - m) * (a[i] - m);
        ++n;
        r.peak = std::max(r.peak, std::fabs(a[i]));
    }
    r.ripple_rms = n ? std::sqrt(sum2 / n) : 0;
    return r;
}

static double min_jerk(double d, double T, double t) {
    const double s = std::min(std::max(t / T, 0.0), 1.0);
    return d * (10 * s * s * s - 15 * s * s * s * s + 6 * s * s * s * s * s);
}

TEST(acceleration_is_smooth_on_short_and_long_moves) {
    // kiichigo x axis at quarter step (coarsest case): 13.33 steps/mm, 100 mm/s, 300 mm/s^2.
    // Minimum-jerk moves at 50 % of the limits, as the Python client / hortis plugin streams them.
    for (double d : {10.0, 350.0}) {
        Sim sim;
        sim.joints.push_back(make_joint("x", 13.333f, 100.0f, 300.0f));
        sim.joints[0].max_start_error = 1000.0f;
        sim.build();
        sim.command(msg::Enable, 1);
        const double T = std::max(1.875 * d / 50.0, std::sqrt(5.774 * d / 150.0));
        const double traj_peak = 5.774 * d / (T * T);
        const Smoothness r = stream_and_measure(sim, [&](double t) { return min_jerk(d, T, t); }, T);
        std::printf("    %.0f mm: trajectory peak accel %.1f, commanded peak %.1f, ripple rms %.1f mm/s^2\n",
                    d, traj_peak, r.peak, r.ripple_rms);
        CHECK(r.peak <= 1.5 * traj_peak + 5.0);          // was: always 300 (the limit)
        CHECK(r.ripple_rms <= 0.1 * traj_peak + 2.0);     // was: 198 (10 mm) and 26 (350 mm)
        CHECK(sim.drv[0].timing_errors == 0);
    }
}

TEST(motion_is_smooth_through_direction_reversals) {
    Sim sim;
    sim.joints.push_back(make_joint("x", 13.333f, 100.0f, 300.0f));
    sim.build();
    sim.command(msg::Enable, 1);
    // 1 Hz oscillation starting at rest: reverses direction every 0.5 s; peak accel 197 mm/s^2.
    const Smoothness r = stream_and_measure(sim, [](double t) { return 5.0 * (1.0 - std::cos(2 * M_PI * t)); }, 3.0);
    std::printf("    reversals: commanded peak %.1f, ripple rms %.1f mm/s^2\n", r.peak, r.ripple_rms);
    CHECK(r.peak <= 1.3 * 197.4 + 5.0);
    CHECK(r.ripple_rms <= 20.0);
    CHECK(sim.drv[0].timing_errors == 0);
    CHECK(sim.drv[0].min_step_gap >= 2);
}

TEST(stream_never_overshoots_between_setpoints) {
    // A step-like stream (hold, jump, hold): the old linear and a naive spline interpolation would
    // either chatter or swing past the setpoints. Monotone interpolation stays inside them.
    Sim sim;
    sim.joints.push_back(make_joint("x", 100.0f, 50.0f, 500.0f));
    sim.joints[0].max_start_error = 100.0f;
    sim.build();
    sim.command(msg::Enable, 1);
    double lo = 0, hi = 0;
    const uint64_t t0 = sim.now_us();
    uint64_t next = t0;
    uint16_t seq = 0;
    sim.run_us(1500000, [&](uint64_t now) {
        if (now >= next) {
            const double t = (now - t0) * 1e-6;
            Setpoint sp;
            sp.seq = seq++;
            sp.position[0] = t < 0.3 ? 0.0f : (t < 0.8 ? float(std::min((t - 0.3) * 40.0, 2.0)) : 2.0f);
            sim.core->push_setpoint(sp);
            next += 10000;
        }
        lo = std::min(lo, sim.physical_units(0));
        hi = std::max(hi, sim.physical_units(0));
    });
    sim.command(msg::Stop, 1);
    sim.run_us(500000);
    CHECK(lo >= -0.005);       // never moved backwards past the start
    CHECK(hi <= 2.0 + 0.011);  // nor past the final setpoint (1 step = 0.01)
    CHECK_NEAR(sim.physical_units(0), 2.0, 0.006);
}

TEST(drain_stop_settles_exactly_on_last_setpoint) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    stream(sim, [](double t, float* p) { p[0] = float(std::fmin(t, 1.0) * 7.0); p[1] = float(std::fmin(t, 1.0) * -3.0); },
           1200000);
    sim.run_us(500000);
    CHECK(sim.status().state == State::Idle);
    CHECK(sim.has_event(EventCode::Stopped));
    CHECK(!sim.has_event(EventCode::WatchdogStop));
    CHECK_NEAR(sim.physical_units(0), 7.0, 0.011);
    CHECK_NEAR(sim.physical_units(1), -3.0, 0.026);
}

TEST(watchdog_decelerates_when_stream_stops) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    // Constant velocity 20 units/s, then the host "dies" (no STOP).
    stream(sim, [](double t, float* p) { p[0] = float(20.0 * t); p[1] = 0; }, 1000000, /*drain=*/false);
    sim.run_us(400000);
    CHECK(sim.has_event(EventCode::StreamUnderrun));
    CHECK(sim.has_event(EventCode::WatchdogStop));
    CHECK(sim.status().state == State::Idle);
    CHECK(sim.status().velocity[0] == 0.0f);
    CHECK(sim.max_abs_acc[0] <= sim.joints[0].max_acceleration * 1.01f);
}

TEST(start_too_far_rejected) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    Setpoint sp;
    sp.position[0] = 5.0f;  // far from 0
    for (int k = 0; k < 4; ++k) { sp.seq = uint16_t(k); sim.core->push_setpoint(sp); }
    sim.run_us(100000);
    CHECK(sim.has_event(EventCode::SetpointRejected));
    CHECK(sim.status().state == State::Idle);
    CHECK(sim.drv[0].pos == 0);
}

TEST(requires_homing_blocks_stream_until_set_position) {
    Sim sim;
    sim.joints.push_back(make_joint("x", 100.0f, 50.0f, 500.0f));
    sim.joints[0].requires_homing = true;
    sim.build();
    sim.command(msg::Enable, 1);
    Setpoint sp;
    for (int k = 0; k < 4; ++k) sim.core->push_setpoint(sp);
    sim.run_us(100000);
    CHECK(sim.has_event(EventCode::SetpointRejected));
    sim.command(msg::SetPosition, 0, 0x01, {2.5f});
    CHECK(sim.last_ack(msg::SetPosition) == int(Result::Ok));
    CHECK(sim.status().homed_mask == 0x01);
    CHECK_NEAR(sim.status().position[0], 2.5, 1e-6);
    sim.events.clear();
    stream(sim, [](double, float* p) { p[0] = 2.5f; }, 100000);
    CHECK(sim.has_event(EventCode::StreamStarted));
}

TEST(soft_limits_clamp_and_brake) {
    Sim sim;
    sim.joints.push_back(make_joint("x", 100.0f, 50.0f, 500.0f));
    sim.joints[0].soft_limits = true;
    sim.joints[0].min_position = -1.0f;
    sim.joints[0].max_position = 3.0f;
    sim.build();
    sim.command(msg::Enable, 1);
    sim.command(msg::SetPosition, 0, 0x01, {0.0f});
    stream(sim, [](double t, float* p) { p[0] = float(30.0 * t); }, 600000);  // asks for 18 units
    sim.run_us(300000);
    CHECK(sim.has_event(EventCode::SoftLimitClamped));
    CHECK(sim.physical_units(0) <= 3.0 + 0.01);
    CHECK_NEAR(sim.physical_units(0), 3.0, 0.02);
}

TEST(limit_switch_alarm_and_escape) {
    Sim sim;
    sim.joints.push_back(make_joint("x", 100.0f, 50.0f, 500.0f));
    SimSwitch sw;
    sw.drv = &sim.drv[0];
    sw.threshold = 300;  // switch physically at +3 units
    sw.is_min = false;
    sim.joints[0].max_switch = &sw;
    sim.joints[0].max_start_error = 100.0f;
    sim.build();
    sim.command(msg::Enable, 1);
    stream(sim, [](double t, float* p) { p[0] = float(10.0 * t); }, 1000000, false);
    CHECK(sim.status().state == State::Alarm);
    CHECK(sim.status().alarm == AlarmCode::LimitSwitch);
    const int64_t stopped_at = sim.drv[0].pos;
    CHECK(stopped_at >= 300 && stopped_at < 310);  // within a few steps of the switch
    // Alarm halts everything and rejects setpoints.
    sim.run_us(50000);
    CHECK(sim.drv[0].pos == stopped_at);
    // Clear; moving further into the switch is blocked, moving away works.
    sim.command(msg::ClearAlarm);
    CHECK(sim.status().state == State::Idle);
    const float here = sim.status().position[0];
    sim.events.clear();
    stream(sim, [here](double t, float* p) { p[0] = here + float(std::fmin(t, 0.3) * -5.0); }, 500000);
    sim.run_us(200000);
    CHECK(sim.status().state == State::Idle);
    CHECK_NEAR(sim.physical_units(0), here - 1.5, 0.02);
}

TEST(homing_sequence_finds_switch) {
    Sim sim;
    sim.joints.push_back(make_joint("z", 400.0f, 10.0f, 100.0f));
    SimSwitch sw;
    sw.drv = &sim.drv[0];
    sw.threshold = -2345;  // switch at physical -5.8625 units
    sw.is_min = true;
    auto& j = sim.joints[0];
    j.min_switch = &sw;
    j.homing.enabled = true;
    j.homing.direction = -1;
    j.homing.seek_velocity = 5.0f;
    j.homing.locate_velocity = 0.5f;
    j.homing.backoff = 1.0f;
    j.homing.home_position = 0.0f;
    j.homing.max_travel = 50.0f;
    j.requires_homing = true;
    sim.build();
    sim.command(msg::Enable, 1);
    sim.command(msg::Home, 0, 0);
    CHECK(sim.last_ack(msg::Home) == int(Result::Ok));
    sim.run_us(8000000);
    CHECK(sim.has_event(EventCode::HomingComplete));
    const Status s = sim.status();
    CHECK(s.state == State::Idle);
    CHECK(s.homed_mask == 0x01);
    // Rests at home_position + backoff (direction -1), i.e. 1.0 unit off the switch.
    CHECK_NEAR(s.position[0], 1.0, 0.003);
    // The switch trigger point (physical -2345 steps) must map to ~home_position (0).
    const double switch_units = s.position[0] - (sim.drv[0].pos - sw.threshold) / 400.0;
    CHECK_NEAR(switch_units, 0.0, 0.01);
    CHECK(sim.drv[0].timing_errors == 0);
}

TEST(homing_on_inverted_axis) {
    // Negative steps_per_unit: joint-negative = motor-positive. The switch sits on the
    // motor-positive side, which is the joint's min end.
    Sim sim;
    sim.joints.push_back(make_joint("y", -13.333f, 100.0f, 300.0f));
    SimSwitch sw;
    sw.drv = &sim.drv[0];
    sw.threshold = 400;  // physical +400 steps from power-up
    sw.is_min = false;   // active when the motor position is >= threshold
    auto& j = sim.joints[0];
    j.min_switch = &sw;
    j.homing.enabled = true;
    j.homing.direction = -1;
    j.homing.seek_velocity = 20.0f;
    j.homing.locate_velocity = 2.0f;
    j.homing.backoff = 5.0f;
    j.homing.max_travel = 500.0f;
    sim.build();
    sim.command(msg::Enable, 1);
    sim.command(msg::Home, 0, 0);
    sim.run_us(10000000);
    CHECK(sim.has_event(EventCode::HomingComplete));
    CHECK(sim.status().state == State::Idle);
    CHECK_NEAR(sim.status().position[0], 5.0, 0.08);           // rests backoff away, positive side
    CHECK(sim.drv[0].pos < sw.threshold);                       // physically off the switch
    CHECK_NEAR((sw.threshold - sim.drv[0].pos) / 13.333, 5.0, 0.2);
    CHECK(sim.drv[0].timing_errors == 0);
}

TEST(homing_fails_without_switch_hit) {
    Sim sim;
    sim.joints.push_back(make_joint("z", 400.0f, 10.0f, 100.0f));
    SimSwitch sw;
    sw.drv = &sim.drv[0];
    sw.threshold = -1000000;  // unreachable
    auto& j = sim.joints[0];
    j.min_switch = &sw;
    j.homing.enabled = true;
    j.homing.seek_velocity = 5.0f;
    j.homing.max_travel = 2.0f;
    sim.build();
    sim.command(msg::Enable, 1);
    sim.command(msg::Home, 0, 0);
    sim.run_us(2000000);
    CHECK(sim.status().state == State::Alarm);
    CHECK(sim.status().alarm == AlarmCode::HomingFailed);
}

TEST(estop_halts_immediately_and_unhomes_moving_joints) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    sim.command(msg::SetPosition, 0, 0x03, {0.0f, 0.0f});
    stream(sim, [](double t, float* p) { p[0] = float(20.0 * t); p[1] = 0; }, 500000, false);
    sim.command(msg::EStop);
    const int64_t at = sim.drv[0].pos;
    sim.run_us(100000);
    CHECK(sim.status().state == State::Alarm);
    CHECK(sim.drv[0].pos == at);
    CHECK((sim.status().homed_mask & 0x01) == 0);  // x was moving
    CHECK((sim.status().homed_mask & 0x02) == 0x02);  // y was not
    sim.command(msg::Enable, 0);
    CHECK(sim.last_ack(msg::Enable) == int(Result::Ok));
    CHECK(!sim.drv[0].enabled);
}

TEST(disable_rejected_while_moving) {
    Sim sim;
    two_axis(sim);
    sim.command(msg::Enable, 1);
    stream(sim, [](double t, float* p) { p[0] = float(5.0 * t); p[1] = 0; }, 300000, false);
    sim.command(msg::Enable, 0);
    CHECK(sim.last_ack(msg::Enable) == int(Result::BadState));
    sim.command(msg::Stop, 0);
    sim.run_us(200000);
    CHECK(sim.status().state == State::Idle);
}

TEST(setpoints_dropped_outside_idle_and_running) {
    Sim sim;
    sim.joints.push_back(make_joint("z", 400.0f, 10.0f, 100.0f));
    SimSwitch sw;
    sw.drv = &sim.drv[0];
    sw.threshold = -400;
    auto& j = sim.joints[0];
    j.min_switch = &sw;
    j.homing.enabled = true;
    j.homing.seek_velocity = 5.0f;
    j.homing.locate_velocity = 1.0f;
    j.homing.backoff = 0.5f;
    j.homing.max_travel = 50.0f;
    j.max_start_error = 100.0f;  // a stale stream would otherwise be accepted
    sim.build();
    sim.command(msg::Enable, 1);
    sim.command(msg::Home, 0, 0);
    // Host streams a far-away target while homing is in progress.
    Setpoint sp;
    sp.position[0] = 20.0f;
    for (int k = 0; k < 10; ++k) { sp.seq = uint16_t(k); sim.core->push_setpoint(sp); sim.run_us(10000); }
    sim.run_us(6000000);
    CHECK(sim.has_event(EventCode::HomingComplete));
    int rejected = 0;
    for (auto& e : sim.events)
        if (e.kind == Event::Kind::Notify && e.code == uint8_t(EventCode::SetpointRejected)) ++rejected;
    CHECK(rejected == 1);                            // reported once, not per setpoint
    CHECK(!sim.has_event(EventCode::StreamStarted)); // stale points never played
    CHECK(sim.status().state == State::Idle);
    CHECK_NEAR(sim.status().position[0], 0.5, 0.01);
}

TEST(config_validation) {
    Sim sim;
    sim.joints.push_back(make_joint("fast", 1000.0f, 100.0f, 100.0f));  // 100k steps/s > 20k
    for (auto& d : sim.drv) d.clock = &sim.tick;
    sim.joints[0].driver = &sim.drv[0];
    MotionCore core(sim.cfg, sim.joints.data(), 1);
    CHECK(core.begin() != nullptr);
}

// ============================================================================ host link
struct LoopbackStream : ByteStream {
    std::deque<uint8_t> rx;
    std::vector<uint8_t> tx;
    int read_byte() override {
        if (rx.empty()) return -1;
        int c = rx.front();
        rx.pop_front();
        return c;
    }
    void write(const uint8_t* d, size_t n) override { tx.insert(tx.end(), d, d + n); }
    void send(const std::vector<uint8_t>& payload) {
        uint8_t f[kMaxEncodedFrame];
        size_t n = encode_frame(payload.data(), payload.size(), f);
        rx.insert(rx.end(), f, f + n);
    }
    std::vector<std::vector<uint8_t>> frames() {
        std::vector<std::vector<uint8_t>> out;
        FrameDecoder dec;
        for (uint8_t b : tx)
            if (dec.push(b) == FrameDecoder::Status::Frame)
                out.emplace_back(dec.payload(), dec.payload() + dec.payload_len());
        tx.clear();
        return out;
    }
};

TEST(hostlink_ping_info_enable_status) {
    Sim sim;
    two_axis(sim);
    sim.collect_events = false;
    LoopbackStream io;
    HostLink link(*sim.core, io);
    io.send({msg::Ping, 0x78, 0x56, 0x34, 0x12});
    io.send({msg::GetInfo});
    io.send({msg::Enable, 1});
    link.poll(sim.now_us());
    sim.run_us(3000);
    link.poll(sim.now_us() + 100000);
    auto frames = io.frames();
    bool pong = false, info = false, ack = false, status = false;
    for (auto& f : frames) {
        if (f[0] == msg::Pong) pong = f.size() == 5 && f[1] == 0x78 && f[4] == 0x12;
        if (f[0] == msg::Info) info = f[1] == kProtocolVersion && f[2] == 2;
        if (f[0] == msg::Ack && f[1] == msg::Enable) ack = f[2] == uint8_t(Result::Ok);
        if (f[0] == msg::Status) status = f.size() == 1 + 4 + 1 + 1 + 2 + 2 + 5 + 1 + 2 * 8;
    }
    CHECK(pong); CHECK(info); CHECK(ack); CHECK(status);
}

TEST(hostlink_rejects_bad_setpoint_length_and_unknown) {
    Sim sim;
    two_axis(sim);
    LoopbackStream io;
    HostLink link(*sim.core, io);
    io.send({msg::Setpoint, 0, 0, 1, 2, 3});
    io.send({0x7E});
    io.rx.push_back(0x05);  // garbage frame
    io.rx.push_back(0x00);
    link.poll(0);
    bool rejected = false, unknown = false, badframe = false;
    for (auto& f : io.frames()) {
        if (f[0] == msg::Event && f[1] == uint8_t(EventCode::SetpointRejected)) rejected = true;
        if (f[0] == msg::Ack && f[1] == 0x7E && f[2] == uint8_t(Result::UnknownCommand)) unknown = true;
        if (f[0] == msg::Ack && f[2] == uint8_t(Result::BadFrame)) badframe = true;
    }
    CHECK(rejected && unknown && badframe);
}

TEST(hostlink_info_fits_with_eight_long_named_joints) {
    Sim sim;
    const char* names[8] = {"joint_number_000", "joint_number_001", "joint_number_002", "joint_number_003",
                            "joint_number_004", "joint_number_005", "joint_number_006", "joint_number_007"};
    for (int i = 0; i < 8; ++i) sim.joints.push_back(make_joint(names[i], 100.0f, 10.0f, 100.0f));
    sim.build();
    LoopbackStream io;
    HostLink link(*sim.core, io);
    io.send({msg::GetInfo});
    link.poll(0);
    bool info = false;
    for (auto& f : io.frames())
        if (f[0] == msg::Info) info = f[2] == 8 && f.size() == 21 + 8 * (1 + 16 + 21);
    CHECK(info);
}

// Writes reference frames for the Python cross-check (host/python/tests).
TEST(write_reference_frames) {
    const char* path = std::getenv("KIICHIGO_FRAMES_OUT");
    if (!path) return;
    Sim sim;
    two_axis(sim);
    sim.collect_events = false;
    LoopbackStream io;
    HostLink link(*sim.core, io);
    io.send({msg::GetInfo});
    io.send({msg::Enable, 1});
    link.poll(0);
    sim.run_us(3000);
    link.poll(1000000);
    FILE* f = std::fopen(path, "wb");
    CHECK(f != nullptr);
    if (f) {
        std::fwrite(io.tx.data(), 1, io.tx.size(), f);
        std::fclose(f);
    }
}

int main() {
    for (auto& t : TestRegistry::all()) {
        const int before = g_failures;
        std::printf("[ RUN  ] %s\n", t.name);
        t.fn();
        std::printf("[ %s ] %s\n", g_failures == before ? " OK " : "FAIL", t.name);
    }
    std::printf("\n%s: %d failure(s) in %zu tests\n", g_failures ? "FAILED" : "PASSED", g_failures,
                TestRegistry::all().size());
    return g_failures ? 1 : 0;
}
