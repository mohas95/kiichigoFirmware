#pragma once
/// @file
/// @brief Message ids and little-endian helpers for the host ↔ controller protocol.
///
/// The full message reference is on the Protocol reference page. Keep
/// host/python/kiichigo/protocol.py in sync with this file, and bump kProtocolVersion when
/// the wire format changes.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace kiichigo {

/// Protocol version reported in INFO.
inline constexpr uint8_t kProtocolVersion = 1;

/// Message ids: `payload[0]` of every frame. Host → controller ids are below 0x80;
/// controller → host ids have bit 7 set.
namespace msg {
inline constexpr uint8_t Ping            = 0x01;  ///< u32 token                -> PONG
inline constexpr uint8_t GetInfo         = 0x02;  ///<                          -> INFO
inline constexpr uint8_t Enable          = 0x10;  ///< u8 on                    -> ACK
inline constexpr uint8_t Home            = 0x11;  ///< u8 joint_mask (0 = all)  -> ACK, EVENTs
inline constexpr uint8_t SetPosition     = 0x12;  ///< u8 mask, f32[n]          -> ACK
inline constexpr uint8_t Stop            = 0x13;  ///< u8 drain                 -> ACK
inline constexpr uint8_t EStop           = 0x14;  ///<                          -> ACK
inline constexpr uint8_t ClearAlarm      = 0x15;  ///<                          -> ACK
inline constexpr uint8_t SetStreamPeriod = 0x16;  ///< u32 period_us            -> ACK
inline constexpr uint8_t Setpoint        = 0x20;  ///< u16 seq, f32[n]          (no ACK)

inline constexpr uint8_t Pong   = 0x81;  ///< u32 token (reply to Ping)
inline constexpr uint8_t Info   = 0x82;  ///< controller description; layout on the Protocol reference page
inline constexpr uint8_t Ack    = 0x83;  ///< u8 command_id, u8 result
inline constexpr uint8_t Status = 0x84;  ///< periodic Status snapshot; layout on the Protocol reference page
inline constexpr uint8_t Event  = 0x85;  ///< u8 code, u8 joint, f32 value
}  // namespace msg

/// Per-joint flag bits in the INFO message.
namespace joint_flag {
inline constexpr uint8_t SoftLimits     = 1u << 0;  ///< soft limits enabled
inline constexpr uint8_t RequiresHoming = 1u << 1;  ///< streams refused until homed
inline constexpr uint8_t CanHome        = 1u << 2;  ///< homing configured
inline constexpr uint8_t HasMinSwitch   = 1u << 3;  ///< has a min switch
inline constexpr uint8_t HasMaxSwitch   = 1u << 4;  ///< has a max switch
}  // namespace joint_flag

/// Appends little-endian values to a fixed buffer. Writes past the end are dropped and
/// clear ok().
class ByteWriter {
public:
    /// Writes into `buf`, at most `cap` bytes.
    ByteWriter(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}
    /// Appends a u8.
    void u8(uint8_t v) { put(&v, 1); }
    /// Appends a little-endian u16.
    void u16(uint16_t v) { uint8_t b[2] = {uint8_t(v), uint8_t(v >> 8)}; put(b, 2); }
    /// Appends a little-endian u32.
    void u32(uint32_t v) {
        uint8_t b[4] = {uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)};
        put(b, 4);
    }
    /// Appends a little-endian IEEE-754 float.
    void f32(float v) { uint32_t u; std::memcpy(&u, &v, 4); u32(u); }
    /// Appends raw bytes.
    void bytes(const void* p, size_t n) { put(static_cast<const uint8_t*>(p), n); }
    /// Bytes written so far.
    size_t size() const { return len_; }
    /// False if any write overflowed the buffer.
    bool ok() const { return ok_; }

private:
    void put(const uint8_t* p, size_t n) {
        if (len_ + n > cap_) { ok_ = false; return; }
        std::memcpy(buf_ + len_, p, n);
        len_ += n;
    }
    uint8_t* buf_;
    size_t cap_;
    size_t len_ = 0;
    bool ok_ = true;
};

/// Reads little-endian values from a buffer. Reads past the end return 0 and clear ok().
class ByteReader {
public:
    /// Reads from `buf`, `len` bytes long.
    ByteReader(const uint8_t* buf, size_t len) : buf_(buf), len_(len) {}
    /// Reads a u8.
    uint8_t u8() { uint8_t v = 0; get(&v, 1); return v; }
    /// Reads a little-endian u16.
    uint16_t u16() { uint8_t b[2] = {}; get(b, 2); return uint16_t(b[0] | (b[1] << 8)); }
    /// Reads a little-endian u32.
    uint32_t u32() {
        uint8_t b[4] = {};
        get(b, 4);
        return uint32_t(b[0]) | (uint32_t(b[1]) << 8) | (uint32_t(b[2]) << 16) | (uint32_t(b[3]) << 24);
    }
    /// Reads a little-endian IEEE-754 float.
    float f32() { uint32_t u = u32(); float v; std::memcpy(&v, &u, 4); return v; }
    /// Bytes not read yet.
    size_t remaining() const { return len_ - pos_; }
    /// False if any read ran past the end.
    bool ok() const { return ok_; }

private:
    void get(uint8_t* p, size_t n) {
        if (pos_ + n > len_) { ok_ = false; std::memset(p, 0, n); return; }
        std::memcpy(p, buf_ + pos_, n);
        pos_ += n;
    }
    const uint8_t* buf_;
    size_t len_;
    size_t pos_ = 0;
    bool ok_ = true;
};

}  // namespace kiichigo
