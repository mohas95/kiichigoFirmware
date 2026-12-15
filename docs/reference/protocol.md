# Protocol

The Python package implements all of this. You only need this page to write a host in another
language. `kiichigo/core/Protocol.h` and `host/python/kiichigo/protocol.py` are the two sources of
truth: change them together and bump `kProtocolVersion` (currently 1).

## Framing

Each message on the wire is:

```
COBS( payload ‖ crc16 ) ‖ 0x00
```

- `0x00` separates frames. A receiver that joins mid-stream resyncs at the next one.
- CRC is CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF), appended little-endian.
- `payload[0]` is the message id. All integers and `f32` values are little-endian.
- `n` = number of joints. Maximum payload is 400 bytes.

## Host → controller

| Id | Name | Body | Reply |
|---|---|---|---|
| 0x01 | PING | u32 token | PONG |
| 0x02 | GET_INFO | (none) | INFO |
| 0x10 | ENABLE | u8 on | ACK |
| 0x11 | HOME | u8 joint_mask (0 = every homeable joint) | ACK, then EVENTs |
| 0x12 | SET_POSITION | u8 mask, f32[n] | ACK |
| 0x13 | STOP | u8 drain | ACK |
| 0x14 | ESTOP | (none) | ACK |
| 0x15 | CLEAR_ALARM | (none) | ACK |
| 0x16 | SET_STREAM_PERIOD | u32 period_us | ACK |
| 0x20 | SETPOINT | u16 seq, f32[n] | none (see STATUS.last_seq) |

## Controller → host

| Id | Name | Body |
|---|---|---|
| 0x81 | PONG | u32 token |
| 0x82 | INFO | u8 version, u8 n, u8 queue_capacity, u8 prefill, u32 stream_period_us, u32 servo_period_us, u32 status_period_us, u32 watchdog_us, then per joint: u8 name_len, name, u8 flags, f32 min, f32 max, f32 vmax, f32 amax, f32 max_start_error |
| 0x83 | ACK | u8 command_id, u8 result |
| 0x84 | STATUS | u32 time_us, u8 state, u8 alarm, u16 flags, u16 last_seq, u8 queue_level, u8 enabled, u8 homed_mask, u8 min_switch_mask, u8 max_switch_mask, u8 n, then per joint f32 position, f32 velocity |
| 0x85 | EVENT | u8 code, u8 joint (0xFF = none), f32 value |

## Codes

| Kind | Values |
|---|---|
| Result | 0 OK, 1 BAD_STATE, 2 NOT_HOMED, 3 BAD_ARGS, 4 QUEUE_FULL, 5 START_TOO_FAR, 6 UNKNOWN_COMMAND, 7 BAD_FRAME (sent with command id 0) |
| State | 0 DISABLED, 1 IDLE, 2 HOMING, 3 RUNNING, 4 STOPPING, 5 ALARM |
| Alarm | 0 NONE, 1 LIMIT_SWITCH, 2 ESTOP, 3 HOMING_FAILED |
| Event | 1 ALARM_RAISED (value = alarm), 2 HOMING_JOINT_DONE, 3 HOMING_COMPLETE, 4 STREAM_STARTED, 5 STREAM_UNDERRUN, 6 WATCHDOG_STOP, 7 SETPOINT_REJECTED (value = result), 8 QUEUE_OVERFLOW, 9 STOPPED, 10 SOFT_LIMIT_CLAMPED |
| STATUS flags | bit0 underrun, bit1 draining, bit2 limit blocking motion |
| INFO joint flags | bit0 soft limits, bit1 requires homing, bit2 can home, bit3 has min switch, bit4 has max switch |

## Message flow

```mermaid
sequenceDiagram
    participant H as Host
    participant P as Pico
    H->>P: GET_INFO
    P-->>H: INFO
    H->>P: ENABLE 1
    P-->>H: ACK OK
    H->>P: HOME 0
    P-->>H: ACK OK
    P-->>H: EVENT HOMING_JOINT_DONE (per joint)
    P-->>H: EVENT HOMING_COMPLETE
    loop every stream period
        H->>P: SETPOINT seq, positions
    end
    P-->>H: EVENT STREAM_STARTED (after prefill)
    P-->>H: STATUS every 20 ms (last_seq, queue_level)
    H->>P: STOP drain=1
    P-->>H: ACK OK
    P-->>H: EVENT STOPPED
```

How the frame encoder and decoder work is covered in
[Architecture §10](../ARCHITECTURE.md#10-communication-framing-hostlink-cross-core-data).
