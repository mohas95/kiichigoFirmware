#pragma once
// A bidirectional byte pipe to the host (USB CDC, UART, TCP socket, ...).

#include <cstddef>
#include <cstdint>

namespace kiichigo {

class ByteStream {
public:
    virtual ~ByteStream() = default;

    // Return the next received byte (0..255), or -1 if nothing is available. Must not block.
    virtual int read_byte() = 0;

    // Send bytes. May block briefly; if the host is not reading, implementations should drop
    // data rather than block forever.
    virtual void write(const uint8_t* data, size_t len) = 0;
};

}  // namespace kiichigo
