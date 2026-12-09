#pragma once
// Wire framing: every message is
//
//     COBS( payload || crc16_le(payload) ) || 0x00
//
// COBS removes all zero bytes so 0x00 can mark frame boundaries; a receiver that joins
// mid-stream resynchronises at the next 0x00. CRC is CRC-16/CCITT-FALSE
// (poly 0x1021, init 0xFFFF, no reflection, no final xor).

#include <cstddef>
#include <cstdint>

namespace kiichigo {

// Largest message is INFO with 8 joints and 16-char names: 21 + 8 * 38 = 325 bytes.
inline constexpr size_t kMaxPayload = 400;
// COBS adds 1 byte per started 254-byte block (<= 2 here); plus 2 CRC bytes and the 0x00.
inline constexpr size_t kMaxEncodedFrame = kMaxPayload + 2 /*crc*/ + 3 /*cobs*/ + 1 /*0x00*/;

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

// Encode `len` bytes into `out`; returns encoded length (no trailing 0x00 added).
// `out` must hold at least len + len/254 + 1 bytes.
size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out);

// Decode `len` COBS bytes (without the 0x00 delimiter). Returns decoded length, or 0 on error.
size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out);

// Build a complete frame (COBS + CRC + delimiter) from a payload. Returns bytes written to
// `out` (size >= kMaxEncodedFrame), or 0 if the payload is too large.
size_t encode_frame(const uint8_t* payload, size_t len, uint8_t* out);

// Incremental receiver. Feed bytes one at a time; when push() returns true a frame with a
// valid CRC is available via payload()/payload_len() until the next push().
class FrameDecoder {
public:
    enum class Status { None, Frame, Error };

    Status push(uint8_t byte);
    const uint8_t* payload() const { return decoded_; }
    size_t payload_len() const { return decoded_len_; }

private:
    uint8_t raw_[kMaxEncodedFrame];
    size_t raw_len_ = 0;
    bool overflow_ = false;
    uint8_t decoded_[kMaxEncodedFrame];
    size_t decoded_len_ = 0;
};

}  // namespace kiichigo
