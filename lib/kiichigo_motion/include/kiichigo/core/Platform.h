#pragma once
// Platform hooks for the portable core.
//
// KIICHIGO_HOT marks functions that run in the step-tick interrupt. On the Pico they are
// placed in RAM (".time_critical" sections are copied to SRAM by the SDK linker scripts) so
// that flash/XIP cache misses caused by the other core cannot delay step pulses.

#if defined(KIICHIGO_PLATFORM_PICO)
#define KIICHIGO_HOT __attribute__((section(".time_critical.kiichigo")))
#else
#define KIICHIGO_HOT
#endif
