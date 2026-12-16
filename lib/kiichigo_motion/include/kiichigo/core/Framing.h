#pragma once
/// @file
/// @brief Wire framing: COBS + CRC-16 frames delimited by 0x00.
///
/// Every message on the wire is `COBS( payload || crc16_le(payload) ) || 0x00`.
///
/// COBS removes all zero bytes so 0x00 can mark frame boundaries; a receiver that joins
/// mid-stream resynchronises at the next 0x00. The CRC is CRC-16/CCITT-FALSE (poly 0x1021,
/// init 0xFFFF, no reflection, no final xor).

#include <cstddef>
#include <cstdint>

namespace kiichigo {

/// Largest payload accepted or sent. The largest message is INFO with 8 joints and
/// 16-character names: 21 + 8 × 38 = 325 bytes.
inline constexpr size_t kMaxPayload = 400;
/// Largest encoded frame: COBS adds 1 byte per started 254-byte block (at most 2 here), plus
/// 2 CRC bytes and the 0x00 delimiter.
inline constexpr size_t kMaxEncodedFrame = kMaxPayload + 2 /*crc*/ + 3 /*cobs*/ + 1 /*0x00*/;

/// CRC-16/CCITT-FALSE of `len` bytes. Pass a previous result as `crc` to continue a CRC.
uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

/// COBS-encodes `len` bytes into `out` (no trailing 0x00 added).
/// `out` must hold at least `len + len/254 + 1` bytes.
/// @return the encoded length.
size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out);

/// Decodes `len` COBS bytes (without the 0x00 delimiter) into `out`.
/// @return the decoded length, or 0 on error.
size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out);

/// Builds a complete frame (CRC + COBS + delimiter) from a payload.
/// @param payload message bytes, `payload[0]` being the message id.
/// @param len payload length.
/// @param out buffer of at least kMaxEncodedFrame bytes.
/// @return bytes written to `out`, or 0 if the payload is larger than kMaxPayload.
size_t encode_frame(const uint8_t* payload, size_t len, uint8_t* out);

/// Incremental frame receiver. Feed received bytes one at a time with push().
class FrameDecoder {
public:
    /// Result of push().
    enum class Status {
        None,   ///< no complete frame yet
        Frame,  ///< a frame with a valid CRC is available via payload() / payload_len()
        Error,  ///< a frame was dropped (bad COBS, bad CRC or too long)
    };

    /// Feeds one received byte. After Status::Frame, the payload stays valid until the next push().
    Status push(uint8_t byte);
    /// Payload of the last complete frame (CRC removed).
    const uint8_t* payload() const { return decoded_; }
    /// Length of payload().
    size_t payload_len() const { return decoded_len_; }

private:
    uint8_t raw_[kMaxEncodedFrame];
    size_t raw_len_ = 0;
    bool overflow_ = false;
    uint8_t decoded_[kMaxEncodedFrame];
    size_t decoded_len_ = 0;
};

}  // namespace kiichigo
