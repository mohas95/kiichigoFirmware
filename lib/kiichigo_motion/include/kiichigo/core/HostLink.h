#pragma once
/// @file
/// @brief HostLink: the binary host protocol over a ByteStream.

#include <cstddef>
#include <cstdint>

#include "kiichigo/core/Framing.h"
#include "kiichigo/core/MotionCore.h"
#include "kiichigo/hal/ByteStream.h"

namespace kiichigo {

/// Speaks the binary protocol over a ByteStream and feeds a MotionCore.
///
/// Runs on the host side (core 0 on the Pico). Each poll():
/// - decodes incoming frames and forwards setpoints and commands to the MotionCore;
/// - answers PING and GET_INFO directly;
/// - forwards the ACK and EVENT messages the MotionCore produces;
/// - sends a STATUS frame every ControllerConfig::status_period_us.
class HostLink {
public:
    /// Both references must outlive the HostLink.
    HostLink(MotionCore& core, ByteStream& io);

    /// Processes received bytes, forwards events and sends STATUS when due. Call continuously.
    /// @param now_us monotonic time in microseconds.
    void poll(uint64_t now_us);

    /// Valid frames received so far (debugging aid).
    uint32_t frames_received() const { return rx_frames_; }
    /// Frames dropped for a bad CRC, bad COBS or overflow (debugging aid).
    uint32_t frame_errors() const { return rx_errors_; }

private:
    void handle_frame(const uint8_t* p, size_t n);
    void send_payload(const uint8_t* p, size_t n);
    void send_ack(uint8_t cmd, Result r);
    void send_event(uint8_t code, uint8_t joint, float value);
    void send_info();
    void send_status();

    MotionCore& core_;
    ByteStream& io_;
    FrameDecoder decoder_;
    // Transmit buffers are members, not locals: core 0's stack on the Pico is only a few KB.
    uint8_t tx_payload_[kMaxPayload];
    uint8_t tx_frame_[kMaxEncodedFrame];
    uint64_t next_status_us_ = 0;
    uint32_t rx_frames_ = 0;
    uint32_t rx_errors_ = 0;
};

}  // namespace kiichigo
