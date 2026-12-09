#include "kiichigo/core/HostLink.h"

#include <cmath>
#include <cstring>

#include "kiichigo/core/Protocol.h"

namespace kiichigo {

HostLink::HostLink(MotionCore& core, ByteStream& io) : core_(core), io_(io) {}

void HostLink::poll(uint64_t now_us) {
    // Bound the work per call so status/events keep flowing under a flood of input.
    for (int budget = 512; budget > 0; --budget) {
        const int c = io_.read_byte();
        if (c < 0) break;
        switch (decoder_.push(static_cast<uint8_t>(c))) {
            case FrameDecoder::Status::Frame:
                ++rx_frames_;
                handle_frame(decoder_.payload(), decoder_.payload_len());
                break;
            case FrameDecoder::Status::Error:
                ++rx_errors_;
                send_ack(0, Result::BadFrame);
                break;
            case FrameDecoder::Status::None:
                break;
        }
    }

    Event ev;
    while (core_.pop_event(ev)) {
        if (ev.kind == Event::Kind::Ack) send_ack(ev.code, static_cast<Result>(ev.result));
        else send_event(ev.code, ev.joint, ev.value);
    }

    if (now_us >= next_status_us_) {
        next_status_us_ = now_us + core_.config().status_period_us;
        send_status();
    }
}

void HostLink::handle_frame(const uint8_t* p, size_t n) {
    ByteReader r(p, n);
    const uint8_t type = r.u8();
    const uint8_t joints = core_.joint_count();

    switch (type) {
        case msg::Ping: {
            const uint32_t token = r.u32();
            uint8_t out[5];
            ByteWriter w(out, sizeof(out));
            w.u8(msg::Pong);
            w.u32(token);
            send_payload(out, w.size());
            return;
        }
        case msg::GetInfo:
            send_info();
            return;

        case msg::Setpoint: {
            if (n != 1 + 2 + 4u * joints) {
                send_event(static_cast<uint8_t>(EventCode::SetpointRejected), kNoJoint,
                           static_cast<float>(Result::BadArgs));
                return;
            }
            Setpoint sp;
            sp.seq = r.u16();
            for (uint8_t i = 0; i < joints; ++i) {
                sp.position[i] = r.f32();
                if (!std::isfinite(sp.position[i])) {
                    send_event(static_cast<uint8_t>(EventCode::SetpointRejected), i,
                               static_cast<float>(Result::BadArgs));
                    return;
                }
            }
            if (!core_.push_setpoint(sp)) {
                send_event(static_cast<uint8_t>(EventCode::QueueOverflow), kNoJoint, static_cast<float>(sp.seq));
            }
            return;
        }

        case msg::Enable:
        case msg::Stop: {
            Command c;
            c.type = type;
            c.arg = r.u8();
            if (!r.ok()) return send_ack(type, Result::BadArgs);
            if (!core_.push_command(c)) send_ack(type, Result::QueueFull);
            return;
        }
        case msg::Home: {
            Command c;
            c.type = type;
            c.mask = r.u8();
            if (!r.ok()) return send_ack(type, Result::BadArgs);
            if (!core_.push_command(c)) send_ack(type, Result::QueueFull);
            return;
        }
        case msg::SetPosition: {
            Command c;
            c.type = type;
            c.mask = r.u8();
            for (uint8_t i = 0; i < joints; ++i) c.values[i] = r.f32();
            if (!r.ok() || r.remaining() != 0) return send_ack(type, Result::BadArgs);
            for (uint8_t i = 0; i < joints; ++i)
                if (!std::isfinite(c.values[i])) return send_ack(type, Result::BadArgs);
            if (!core_.push_command(c)) send_ack(type, Result::QueueFull);
            return;
        }
        case msg::EStop:
        case msg::ClearAlarm: {
            Command c;
            c.type = type;
            if (!core_.push_command(c)) send_ack(type, Result::QueueFull);
            return;
        }
        case msg::SetStreamPeriod: {
            Command c;
            c.type = type;
            c.arg = r.u32();
            if (!r.ok()) return send_ack(type, Result::BadArgs);
            if (!core_.push_command(c)) send_ack(type, Result::QueueFull);
            return;
        }
        default:
            send_ack(type, Result::UnknownCommand);
            return;
    }
}

void HostLink::send_payload(const uint8_t* p, size_t n) {
    const size_t len = encode_frame(p, n, tx_frame_);
    if (len) io_.write(tx_frame_, len);
}

void HostLink::send_ack(uint8_t cmd, Result r) {
    const uint8_t out[3] = {msg::Ack, cmd, static_cast<uint8_t>(r)};
    send_payload(out, sizeof(out));
}

void HostLink::send_event(uint8_t code, uint8_t joint, float value) {
    uint8_t out[7];
    ByteWriter w(out, sizeof(out));
    w.u8(msg::Event);
    w.u8(code);
    w.u8(joint);
    w.f32(value);
    send_payload(out, w.size());
}

void HostLink::send_info() {
    uint8_t* out = tx_payload_;
    ByteWriter w(out, sizeof(tx_payload_));
    const ControllerConfig& c = core_.config();
    w.u8(msg::Info);
    w.u8(kProtocolVersion);
    w.u8(core_.joint_count());
    w.u8(static_cast<uint8_t>(MotionCore::setpoint_queue_capacity()));
    w.u8(c.stream_prefill);
    w.u32(core_.stream_period_us());
    w.u32(c.servo_period_us);
    w.u32(c.status_period_us);
    w.u32(c.watchdog_timeout_us);
    for (uint8_t i = 0; i < core_.joint_count(); ++i) {
        const JointConfig& j = core_.joint(i);
        size_t name_len = std::strlen(j.name);
        if (name_len > 16) name_len = 16;
        uint8_t flags = 0;
        if (j.soft_limits) flags |= joint_flag::SoftLimits;
        if (j.requires_homing) flags |= joint_flag::RequiresHoming;
        if (j.homing.enabled) flags |= joint_flag::CanHome;
        if (j.min_switch) flags |= joint_flag::HasMinSwitch;
        if (j.max_switch) flags |= joint_flag::HasMaxSwitch;
        w.u8(static_cast<uint8_t>(name_len));
        w.bytes(j.name, name_len);
        w.u8(flags);
        w.f32(j.min_position);
        w.f32(j.max_position);
        w.f32(j.max_velocity);
        w.f32(j.max_acceleration);
        w.f32(j.max_start_error);
    }
    if (w.ok()) send_payload(out, w.size());
}

void HostLink::send_status() {
    Status s;
    core_.read_status(s);
    uint8_t* out = tx_payload_;
    ByteWriter w(out, sizeof(tx_payload_));
    w.u8(msg::Status);
    w.u32(s.time_us);
    w.u8(static_cast<uint8_t>(s.state));
    w.u8(static_cast<uint8_t>(s.alarm));
    w.u16(s.flags);
    w.u16(s.last_seq);
    w.u8(s.queue_level);
    w.u8(s.enabled);
    w.u8(s.homed_mask);
    w.u8(s.min_switch_mask);
    w.u8(s.max_switch_mask);
    w.u8(core_.joint_count());
    for (uint8_t i = 0; i < core_.joint_count(); ++i) {
        w.f32(s.position[i]);
        w.f32(s.velocity[i]);
    }
    send_payload(out, w.size());
}

}  // namespace kiichigo
