#include "kiichigo/pico/UsbCdcStream.h"

#include "pico/stdio.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"

namespace kiichigo::pico {

int UsbCdcStream::read_byte() {
    const int c = getchar_timeout_us(0);
    return c == PICO_ERROR_TIMEOUT ? -1 : (c & 0xFF);
}

void UsbCdcStream::write(const uint8_t* data, size_t len) {
    if (!stdio_usb_connected()) return;  // nobody listening: drop instead of blocking
    // Raw write: no newline appended, no CR/LF translation (binary-safe).
    stdio_put_string(reinterpret_cast<const char*>(data), static_cast<int>(len), false, false);
}

}  // namespace kiichigo::pico
