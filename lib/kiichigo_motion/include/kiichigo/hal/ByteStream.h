#pragma once
/// @file
/// @brief Transport interface: a bidirectional byte pipe to the host.

#include <cstddef>
#include <cstdint>

namespace kiichigo {

/// A bidirectional byte pipe to the host (USB CDC, UART, TCP socket, ...).
///
/// HostLink reads and writes the protocol through this interface. Implement it to run the
/// protocol over a different transport. Shipped implementation: pico::UsbCdcStream.
class ByteStream {
public:
    virtual ~ByteStream() = default;

    /// Returns the next received byte (0..255), or -1 if nothing is available. Must not block.
    virtual int read_byte() = 0;

    /// Sends `len` bytes. May block briefly; if the host is not reading, implementations
    /// should drop data rather than block forever.
    virtual void write(const uint8_t* data, size_t len) = 0;
};

}  // namespace kiichigo
