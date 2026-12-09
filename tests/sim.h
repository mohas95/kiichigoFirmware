#pragma once
// Tiny test framework + a tick-accurate simulation of drivers and limit switches.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <vector>

#include "kiichigo/core/MotionCore.h"
#include "kiichigo/core/Protocol.h"

// ---------------------------------------------------------------- mini test framework
struct TestRegistry {
    struct T { const char* name; void (*fn)(); };
    static std::vector<T>& all() { static std::vector<T> v; return v; }
};
inline int g_failures = 0;
#define TEST(name)                                                              \
    static void name();                                                         \
    static const bool name##_reg = (TestRegistry::all().push_back({#name, name}), true); \
    static void name()
#define CHECK(cond)                                                                       \
    do {                                                                                  \
        if (!(cond)) {                                                                    \
            std::printf("    FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
            ++g_failures;                                                                 \
        }                                                                                 \
    } while (0)
#define CHECK_NEAR(a, b, tol)                                                             \
    do {                                                                                  \
        const double _a = (a), _b = (b);                                                  \
        if (!(std::fabs(_a - _b) <= (tol))) {                                             \
            std::printf("    FAIL %s:%d: %s = %g, expected %g +- %g\n", __FILE__, __LINE__, \
                        #a, _a, _b, double(tol));                                         \
            ++g_failures;                                                                 \
        }                                                                                 \
    } while (0)

// ---------------------------------------------------------------- simulated hardware
struct SimDriver : kiichigo::StepperDriver {
    const uint64_t* clock = nullptr;  // current tick
    int64_t pos = 0;                  // physical step position
    bool dir = true, high = false, enabled = false;
    uint64_t last_dir_tick = UINT64_MAX, last_rise = UINT64_MAX;
    uint64_t min_step_gap = UINT64_MAX;
    int timing_errors = 0;
    int64_t steps_while_disabled = 0;

    void step_high() override {
        const uint64_t t = *clock;
        if (high) ++timing_errors;                      // rising edge while high
        if (t == last_dir_tick) ++timing_errors;        // no DIR setup time
        if (last_rise != UINT64_MAX) {
            const uint64_t gap = t - last_rise;
            if (gap < min_step_gap) min_step_gap = gap;
        }
        if (!enabled) ++steps_while_disabled;
        high = true;
        last_rise = t;
        pos += dir ? 1 : -1;
    }
    void step_low() override { high = false; }
    void set_direction(bool f) override {
        if (high) ++timing_errors;  // DIR changed during pulse
        dir = f;
        last_dir_tick = *clock;
    }
    void set_enabled(bool e) override { enabled = e; }
};

// Active when the driver's physical position is at/below (min) or at/above (max) a threshold.
struct SimSwitch : kiichigo::DigitalInput {
    const SimDriver* drv = nullptr;
    int64_t threshold = 0;
    bool is_min = true;
    bool read() override { return is_min ? drv->pos <= threshold : drv->pos >= threshold; }
};

struct Sim {
    kiichigo::ControllerConfig cfg;
    std::vector<kiichigo::JointConfig> joints;
    SimDriver drv[kiichigo::kMaxJoints];
    uint64_t tick = 0;
    kiichigo::MotionCore* core = nullptr;
    std::vector<kiichigo::Event> events;
    std::vector<kiichigo::Status> trace;  // one per servo cycle
    float max_abs_vel[kiichigo::kMaxJoints] = {};
    float max_abs_acc[kiichigo::kMaxJoints] = {};
    bool collect_events = true;  // false when a HostLink should receive the events

    Sim() { for (auto& d : drv) d.clock = &tick; }
    ~Sim() { delete core; }

    void build() {
        for (size_t i = 0; i < joints.size(); ++i) joints[i].driver = &drv[i];
        core = new kiichigo::MotionCore(cfg, joints.data(), uint8_t(joints.size()));
        const char* err = core->begin();
        if (err) std::printf("    begin() error: %s\n", err);
        CHECK(err == nullptr);
    }

    uint64_t now_us() const { return tick * cfg.step_period_us; }

    // Advance simulated time. `each_servo` runs before every servo update (host actions).
    void run_us(uint64_t us, const std::function<void(uint64_t)>& each_servo = nullptr) {
        const uint64_t end = now_us() + us;
        const uint32_t ticks_per_servo = cfg.servo_period_us / cfg.step_period_us;
        while (now_us() < end) {
            core->step_tick();
            if (tick % ticks_per_servo == 0) {
                if (each_servo) each_servo(now_us());
                core->servo_update(now_us());
                kiichigo::Status s;
                core->read_status(s);
                if (!trace.empty()) {
                    const float dt = cfg.servo_period_us * 1e-6f;
                    for (size_t i = 0; i < joints.size(); ++i) {
                        max_abs_vel[i] = std::fmax(max_abs_vel[i], std::fabs(s.velocity[i]));
                        max_abs_acc[i] = std::fmax(max_abs_acc[i],
                                                   std::fabs(s.velocity[i] - trace.back().velocity[i]) / dt);
                    }
                }
                trace.push_back(s);
                kiichigo::Event e;
                while (collect_events && core->pop_event(e)) events.push_back(e);
            }
            ++tick;
        }
    }

    void command(uint8_t type, uint32_t arg = 0, uint8_t mask = 0, std::vector<float> values = {}) {
        kiichigo::Command c;
        c.type = type;
        c.arg = arg;
        c.mask = mask;
        for (size_t i = 0; i < values.size(); ++i) c.values[i] = values[i];
        CHECK(core->push_command(c));
        run_us(cfg.servo_period_us * 2);
    }

    kiichigo::Status status() const { kiichigo::Status s; core->read_status(s); return s; }

    bool has_event(kiichigo::EventCode code) const {
        for (auto& e : events)
            if (e.kind == kiichigo::Event::Kind::Notify && e.code == uint8_t(code)) return true;
        return false;
    }
    int last_ack(uint8_t cmd) const {
        for (auto it = events.rbegin(); it != events.rend(); ++it)
            if (it->kind == kiichigo::Event::Kind::Ack && it->code == cmd) return it->result;
        return -1;
    }
    double physical_units(size_t i) const { return double(drv[i].pos) / joints[i].steps_per_unit; }
};

inline kiichigo::JointConfig make_joint(const char* name, float spu, float vmax, float amax) {
    kiichigo::JointConfig j;
    j.name = name;
    j.steps_per_unit = spu;
    j.max_velocity = vmax;
    j.max_acceleration = amax;
    j.max_start_error = 0.5f;
    return j;
}
