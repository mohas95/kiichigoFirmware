#include "kiichigo/core/Framing.h"


namespace kiichigo {

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

size_t cobs_encode(const uint8_t* in, size_t len, uint8_t* out) {
    size_t code_idx = 0;
    size_t out_idx = 1;
    uint8_t code = 1;
    for (size_t i = 0; i < len; ++i) {
        if (in[i] == 0) {
            out[code_idx] = code;
            code_idx = out_idx++;
            code = 1;
        } else {
            out[out_idx++] = in[i];
            if (++code == 0xFF) {
                out[code_idx] = code;
                code_idx = out_idx++;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    return out_idx;
}

size_t cobs_decode(const uint8_t* in, size_t len, uint8_t* out) {
    size_t in_idx = 0;
    size_t out_idx = 0;
    while (in_idx < len) {
        const uint8_t code = in[in_idx++];
        if (code == 0) return 0;
        for (uint8_t i = 1; i < code; ++i) {
            if (in_idx >= len) return 0;
            const uint8_t b = in[in_idx++];
            if (b == 0) return 0;
            out[out_idx++] = b;
        }
        if (code != 0xFF && in_idx < len) out[out_idx++] = 0;
    }
    return out_idx;
}

size_t encode_frame(const uint8_t* payload, size_t len, uint8_t* out) {
    if (len == 0 || len > kMaxPayload) return 0;
    // COBS-encode payload || crc16_le on the fly (no temporary buffer: keeps the stack small).
    size_t code_idx = 0;
    size_t out_idx = 1;
    uint8_t code = 1;
    auto put = [&](uint8_t b) {
        if (b == 0) {
            out[code_idx] = code;
            code_idx = out_idx++;
            code = 1;
        } else {
            out[out_idx++] = b;
            if (++code == 0xFF) {
                out[code_idx] = code;
                code_idx = out_idx++;
                code = 1;
            }
        }
    };
    for (size_t i = 0; i < len; ++i) put(payload[i]);
    const uint16_t crc = crc16_ccitt(payload, len);
    put(static_cast<uint8_t>(crc & 0xFF));
    put(static_cast<uint8_t>(crc >> 8));
    out[code_idx] = code;
    out[out_idx++] = 0x00;
    return out_idx;
}

FrameDecoder::Status FrameDecoder::push(uint8_t byte) {
    if (byte != 0x00) {
        if (raw_len_ < sizeof(raw_)) {
            raw_[raw_len_++] = byte;
        } else {
            overflow_ = true;
        }
        return Status::None;
    }

    // Delimiter: try to decode what we have.
    const size_t raw_len = raw_len_;
    const bool overflow = overflow_;
    raw_len_ = 0;
    overflow_ = false;
    if (raw_len == 0) return Status::None;  // empty frame / idle delimiter
    if (overflow) return Status::Error;

    const size_t n = cobs_decode(raw_, raw_len, decoded_);
    if (n < 3) return Status::Error;  // need >= 1 payload byte + 2 crc bytes
    const uint16_t rx_crc = static_cast<uint16_t>(decoded_[n - 2] | (decoded_[n - 1] << 8));
    if (crc16_ccitt(decoded_, n - 2) != rx_crc) return Status::Error;
    decoded_len_ = n - 2;
    return Status::Frame;
}

}  // namespace kiichigo
