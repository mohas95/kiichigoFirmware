#include "kiichigo/pico/Runtime.h"

#include <atomic>

#include "pico/multicore.h"
#include "pico/stdlib.h"
#include "pico/time.h"

namespace kiichigo::pico {

namespace {
MotionCore* g_core = nullptr;
repeating_timer_t g_step_timer;
std::atomic<uint32_t> g_overruns{0};

bool __not_in_flash_func(step_timer_cb)(repeating_timer_t*) {
    g_core->step_tick();
    return true;  // keep repeating
}

void core1_main() {
    MotionCore& core = *g_core;
    const ControllerConfig& cfg = core.config();

    // An alarm pool created on core 1 delivers its interrupts on core 1.
    alarm_pool_t* pool = alarm_pool_create_with_unused_hardware_alarm(2);
    // Negative delay = fixed period between callback starts (not between end and start).
    alarm_pool_add_repeating_timer_us(pool, -static_cast<int64_t>(cfg.step_period_us), step_timer_cb,
                                      nullptr, &g_step_timer);

    uint64_t next = time_us_64();
    for (;;) {
        next += cfg.servo_period_us;
        while (static_cast<int64_t>(time_us_64() - next) < 0) tight_loop_contents();
        core.servo_update(next);
        const uint64_t now = time_us_64();
        if (now - next > cfg.servo_period_us) {  // fell behind: count it and resynchronise
            g_overruns.store(g_overruns.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
            next = now;
        }
    }
}
}  // namespace

void start_motion_core(MotionCore& core) {
    g_core = &core;
    multicore_launch_core1(core1_main);
}

void run(MotionCore& core, HostLink& link) {
    start_motion_core(core);
    for (;;) {
        link.poll(time_us_64());
        tight_loop_contents();
    }
}

uint32_t servo_overruns() { return g_overruns.load(std::memory_order_relaxed); }

}  // namespace kiichigo::pico
