#pragma once
/// @file
/// @brief Platform hooks for the portable core.

/// @def KIICHIGO_HOT
/// Marks a function that runs in the step-tick interrupt. On the Pico it is placed in RAM
/// (".time_critical" sections are copied to SRAM by the SDK linker scripts) so that flash
/// cache misses caused by the other core cannot delay step pulses. Expands to nothing on
/// other platforms.
#if defined(KIICHIGO_PLATFORM_PICO)
#define KIICHIGO_HOT __attribute__((section(".time_critical.kiichigo")))
#else
#define KIICHIGO_HOT
#endif
