#pragma once
// Dual-core runtime for the RP2040 / RP2350.
//
//   core 1: step_tick() from a core-local hardware alarm every step_period_us, and
//           servo_update() in a busy loop every servo_period_us. Nothing else runs there,
//           so USB traffic or your own code on core 0 can never delay motion or limit checks.
//   core 0: whatever you like; call HostLink::poll() often (run() does this for you).

#include "kiichigo/core/HostLink.h"
#include "kiichigo/core/MotionCore.h"

namespace kiichigo::pico {

// Start the motion side on core 1. `core.begin()` must have succeeded. Call once.
// Anything core 1 touches (drivers, switch inputs, the MCP23S17 if used) must outlive it,
// so create those objects as globals/statics, not locals of a function that returns.
void start_motion_core(MotionCore& core);

// start_motion_core() + poll the host link forever on core 0.
[[noreturn]] void run(MotionCore& core, HostLink& link);

// Number of servo cycles that started late by more than one period (core 1 overloaded).
uint32_t servo_overruns();

}  // namespace kiichigo::pico
