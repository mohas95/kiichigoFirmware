#pragma once
// Microchip MCP23S17 16-bit SPI GPIO expander (IOCON.BANK = 0 register map).
//
// The SPI bus must be initialised by the caller (spi_init + gpio_set_function). The chip is
// accessed from whichever core calls it: with kiichigo, limit switches on the expander are
// read from core 1, so don't use the same expander from core 0 after the runtime starts.

#include <cstdint>

#include "hardware/spi.h"

namespace kiichigo::pico {

class MCP23S17 {
public:
    enum class Reg : uint8_t {
        IODIRA = 0x00, IODIRB = 0x01, IPOLA = 0x02, IPOLB = 0x03,
        GPINTENA = 0x04, GPINTENB = 0x05, DEFVALA = 0x06, DEFVALB = 0x07,
        INTCONA = 0x08, INTCONB = 0x09, IOCON = 0x0A,
        GPPUA = 0x0C, GPPUB = 0x0D, INTFA = 0x0E, INTFB = 0x0F,
        INTCAPA = 0x10, INTCAPB = 0x11, GPIOA = 0x12, GPIOB = 0x13,
        OLATA = 0x14, OLATB = 0x15,
    };

    // hw_addr: A2..A1..A0 strap value. Non-zero addresses also need IOCON.HAEN (set_hardware_addressing).
    MCP23S17(spi_inst_t* spi, uint cs_pin, uint8_t hw_addr = 0);

    void write_reg(Reg reg, uint8_t value);
    uint8_t read_reg(Reg reg);

    // Port-wide helpers. `port` is 'A' or 'B' (case-insensitive).
    uint8_t read_port(char port);
    void write_port(char port, uint8_t value);

    // Read a port, reusing a recent value if it is younger than max_age_us. Lets several
    // inputs on the same port share one SPI transaction per servo cycle.
    uint8_t read_port_cached(char port, uint32_t max_age_us);

    // Per-pin helpers (read-modify-write).
    void pin_mode(char port, uint8_t pin, bool input);
    void set_pullup(char port, uint8_t pin, bool enable);
    void set_polarity(char port, uint8_t pin, bool invert);
    void digital_write(char port, uint8_t pin, bool level);
    bool digital_read(char port, uint8_t pin);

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
