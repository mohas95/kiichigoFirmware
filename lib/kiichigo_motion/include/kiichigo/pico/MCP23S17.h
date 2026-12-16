#pragma once
/// @file
/// @brief Driver for the Microchip MCP23S17 SPI GPIO expander.

#include <cstdint>

#include "hardware/spi.h"

namespace kiichigo::pico {

/// Microchip MCP23S17 16-bit SPI GPIO expander (IOCON.BANK = 0 register map).
///
/// The SPI bus must be initialised by the caller (`spi_init` + `gpio_set_function`). The chip
/// is accessed from whichever core calls it. Limit switches on the expander are read from
/// core 1, so don't use the same expander from core 0 after the runtime starts.
class MCP23S17 {
public:
    /// Register addresses (IOCON.BANK = 0).
    enum class Reg : uint8_t {
        IODIRA = 0x00, IODIRB = 0x01, IPOLA = 0x02, IPOLB = 0x03,
        GPINTENA = 0x04, GPINTENB = 0x05, DEFVALA = 0x06, DEFVALB = 0x07,
        INTCONA = 0x08, INTCONB = 0x09, IOCON = 0x0A,
        GPPUA = 0x0C, GPPUB = 0x0D, INTFA = 0x0E, INTFB = 0x0F,
        INTCAPA = 0x10, INTCAPB = 0x11, GPIOA = 0x12, GPIOB = 0x13,
        OLATA = 0x14, OLATB = 0x15,
    };

    /// @param spi initialised SPI instance.
    /// @param cs_pin chip-select GPIO (driven by this class).
    /// @param hw_addr A2..A0 strap value. Non-zero addresses also need set_hardware_addressing(true).
    MCP23S17(spi_inst_t* spi, uint cs_pin, uint8_t hw_addr = 0);

    /// Writes one register.
    void write_reg(Reg reg, uint8_t value);
    /// Reads one register.
    uint8_t read_reg(Reg reg);

    /// Reads a port's input levels. `port` is 'A' or 'B' (case-insensitive).
    uint8_t read_port(char port);
    /// Writes a port's output latch.
    void write_port(char port, uint8_t value);

    /// Reads a port, reusing a recent value if it is younger than max_age_us. Lets several
    /// inputs on the same port share one SPI transaction per servo cycle.
    uint8_t read_port_cached(char port, uint32_t max_age_us);

    /// Sets a pin's direction (read-modify-write).
    void pin_mode(char port, uint8_t pin, bool input);
    /// Enables or disables a pin's internal pull-up.
    void set_pullup(char port, uint8_t pin, bool enable);
    /// Inverts a pin's input polarity in hardware.
    void set_polarity(char port, uint8_t pin, bool invert);
    /// Sets an output pin's level.
    void digital_write(char port, uint8_t pin, bool level);
    /// Reads one pin's level.
    bool digital_read(char port, uint8_t pin);

    /// Enables hardware addressing (IOCON.HAEN), needed for non-zero `hw_addr`.
    void set_hardware_addressing(bool enable);

private:
    static bool is_a(char p) { return p == 'A' || p == 'a'; }
    static Reg pick(char p, Reg a, Reg b) { return is_a(p) ? a : b; }
    void update_bit(Reg reg, uint8_t pin, bool set);
    uint8_t opcode(bool read) const { return uint8_t(0x40 | (addr_ << 1) | (read ? 1 : 0)); }

    spi_inst_t* spi_;
    uint cs_;
    uint8_t addr_;
    uint8_t cache_[2] = {0, 0};
    uint64_t cache_time_[2] = {0, 0};
    bool cache_valid_[2] = {false, false};
};

}  // namespace kiichigo::pico
