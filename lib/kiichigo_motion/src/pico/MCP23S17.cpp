#include "kiichigo/pico/MCP23S17.h"

#include "hardware/gpio.h"
#include "pico/time.h"

namespace kiichigo::pico {

MCP23S17::MCP23S17(spi_inst_t* spi, uint cs_pin, uint8_t hw_addr)
    : spi_(spi), cs_(cs_pin), addr_(uint8_t(hw_addr & 0x07)) {
    gpio_init(cs_);
    gpio_put(cs_, true);
    gpio_set_dir(cs_, GPIO_OUT);
}

void MCP23S17::write_reg(Reg reg, uint8_t value) {
    const uint8_t buf[3] = {opcode(false), static_cast<uint8_t>(reg), value};
    gpio_put(cs_, false);
    spi_write_blocking(spi_, buf, 3);
    gpio_put(cs_, true);
}

uint8_t MCP23S17::read_reg(Reg reg) {
    const uint8_t tx[3] = {opcode(true), static_cast<uint8_t>(reg), 0x00};
    uint8_t rx[3] = {0, 0, 0};
    gpio_put(cs_, false);
    spi_write_read_blocking(spi_, tx, rx, 3);
    gpio_put(cs_, true);
    return rx[2];
}

uint8_t MCP23S17::read_port(char port) { return read_reg(pick(port, Reg::GPIOA, Reg::GPIOB)); }
void MCP23S17::write_port(char port, uint8_t value) { write_reg(pick(port, Reg::OLATA, Reg::OLATB), value); }

uint8_t MCP23S17::read_port_cached(char port, uint32_t max_age_us) {
    const int idx = is_a(port) ? 0 : 1;
    const uint64_t now = time_us_64();
    if (!cache_valid_[idx] || now - cache_time_[idx] > max_age_us) {
        cache_[idx] = read_port(port);
        cache_time_[idx] = now;
        cache_valid_[idx] = true;
    }
    return cache_[idx];
}

void MCP23S17::update_bit(Reg reg, uint8_t pin, bool set) {
    pin &= 0x07;
    uint8_t v = read_reg(reg);
    v = set ? uint8_t(v | (1u << pin)) : uint8_t(v & ~(1u << pin));
    write_reg(reg, v);
}

void MCP23S17::pin_mode(char port, uint8_t pin, bool input) { update_bit(pick(port, Reg::IODIRA, Reg::IODIRB), pin, input); }
void MCP23S17::set_pullup(char port, uint8_t pin, bool enable) { update_bit(pick(port, Reg::GPPUA, Reg::GPPUB), pin, enable); }
void MCP23S17::set_polarity(char port, uint8_t pin, bool invert) { update_bit(pick(port, Reg::IPOLA, Reg::IPOLB), pin, invert); }
void MCP23S17::digital_write(char port, uint8_t pin, bool level) { update_bit(pick(port, Reg::OLATA, Reg::OLATB), pin, level); }
bool MCP23S17::digital_read(char port, uint8_t pin) { return (read_port(port) >> (pin & 0x07)) & 0x01; }

void MCP23S17::set_hardware_addressing(bool enable) {
    // IOCON.HAEN = bit 3. Note: HAEN applies to every MCP23S17 on the same CS line.
    uint8_t v = read_reg(Reg::IOCON);
    v = enable ? uint8_t(v | 0x08) : uint8_t(v & ~0x08);
    write_reg(Reg::IOCON, v);
}

}  // namespace kiichigo::pico
