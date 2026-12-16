#pragma once
/// @file
/// @brief UsbCdcStream: ByteStream over the Pico SDK's USB CDC stdio.

#include "kiichigo/hal/ByteStream.h"

namespace kiichigo::pico {

/// ByteStream over the Pico SDK's USB CDC stdio (stdio_usb).
///
/// Call `stdio_init_all()` (or `stdio_usb_init()`) first, with
/// `pico_enable_stdio_usb(<target> 1)` in CMake. The protocol is binary: do not `printf()`
/// anything in your firmware, it would corrupt the frame stream (the host resyncs, but
/// messages are lost).
class UsbCdcStream : public ByteStream {
public:
    /// Next received byte, or -1 if none. Never blocks.
    int read_byte() override;
    /// Writes raw bytes to USB.
    void write(const uint8_t* data, size_t len) override;
};

}  // namespace kiichigo::pico
