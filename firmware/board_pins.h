#pragma once
// kiichigo board pinout (Raspberry Pi Pico 2 W).
// Everything board-specific that is *electrical* lives here; mechanical/motion settings
// live in main.cpp.

#include <cstdint>

namespace board {

// ---- Stepper drivers: TB67S128FTG x3 -------------------------------------------------
struct Tb67Pins { uint8_t dir, step, stby, mode0, mode1, mode2; };

inline constexpr Tb67Pins kZDriver{0, 1, 2, 3, 4, 5};
inline constexpr Tb67Pins kYDriver{6, 7, 8, 9, 10, 11};
inline constexpr Tb67Pins kXDriver{12, 13, 14, 15, 26, 27};

// ---- MCP23S17 GPIO expander on SPI0 (limit switches) ---------------------------------
inline constexpr uint8_t kSpiMiso = 16;
inline constexpr uint8_t kSpiCs   = 17;
inline constexpr uint8_t kSpiSck  = 18;
inline constexpr uint8_t kSpiMosi = 19;
inline constexpr uint8_t kMcpInt  = 20;   // INTA, wired but unused (switches are polled at 1 kHz)
inline constexpr uint32_t kSpiBaud = 1'000'000;

// Limit switches on expander port A, active-low with internal pull-ups.
inline constexpr char kLimitPort = 'A';
inline constexpr uint8_t kXLimitPin = 0;
inline constexpr uint8_t kYLimitPin = 1;
inline constexpr uint8_t kZLimitPin = 2;

// ---- Fan MOSFET ----------------------------------------------------------------------
inline constexpr uint8_t kFanPwm = 22;

}  // namespace board
