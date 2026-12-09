#pragma once
// ByteStream over the Pico SDK's USB CDC stdio (stdio_usb).
//
// Call stdio_init_all() (or stdio_usb_init()) first, with pico_enable_stdio_usb(<target> 1).
// The protocol is binary: do NOT printf() anything to stdout in your firmware, it would
// corrupt the frame stream (the host would just resync, but you lose messages).

#include "kiichigo/hal/ByteStream.h"

namespace kiichigo::pico {

class UsbCdcStream : public ByteStream {
public:
    int read_byte() override;
    void write(const uint8_t* data, size_t len) override;
};

}  // namespace kiichigo::pico
