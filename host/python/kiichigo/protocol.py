"""Wire protocol for kiichigo_motion: message ids, framing, encoders and decoders.

Mirror of `lib/kiichigo_motion/include/kiichigo/core/Protocol.h`; change both together.

Frame on the wire: `COBS( payload || crc16_le(payload) ) || 0x00`. `payload[0]` is the
message id. All integers and floats are little-endian.
"""

from __future__ import annotations

import enum
import struct
from dataclasses import dataclass, field
from typing import List, Optional

PROTOCOL_VERSION = 1
"""Protocol version this package speaks; must match INFO from the controller."""


class Msg(enum.IntEnum):
    """Message ids (`payload[0]`). Host → controller ids are below 0x80."""

    # host -> controller
    PING = 0x01
    GET_INFO = 0x02
    ENABLE = 0x10
    HOME = 0x11
    SET_POSITION = 0x12
    STOP = 0x13
    ESTOP = 0x14
    CLEAR_ALARM = 0x15
    SET_STREAM_PERIOD = 0x16
    SETPOINT = 0x20
    # controller -> host
    PONG = 0x81
    INFO = 0x82
    ACK = 0x83
    STATUS = 0x84
    EVENT = 0x85


class State(enum.IntEnum):
    """Controller state machine states."""

    DISABLED = 0
    IDLE = 1
    HOMING = 2
    RUNNING = 3
    STOPPING = 4
    ALARM = 5


class AlarmCode(enum.IntEnum):
    """Why the controller entered ALARM."""

    NONE = 0
    LIMIT_SWITCH = 1
    ESTOP = 2
    HOMING_FAILED = 3


class Result(enum.IntEnum):
    """Result codes carried in ACK frames."""

    OK = 0
    BAD_STATE = 1
    NOT_HOMED = 2
    BAD_ARGS = 3
    QUEUE_FULL = 4
    START_TOO_FAR = 5
    UNKNOWN_COMMAND = 6
    BAD_FRAME = 7


class EventCode(enum.IntEnum):
    """Asynchronous notifications carried in EVENT frames."""

    ALARM_RAISED = 1
    HOMING_JOINT_DONE = 2
    HOMING_COMPLETE = 3
    STREAM_STARTED = 4
    STREAM_UNDERRUN = 5
    WATCHDOG_STOP = 6
    SETPOINT_REJECTED = 7
    QUEUE_OVERFLOW = 8
    STOPPED = 9
    SOFT_LIMIT_CLAMPED = 10


class StatusFlag(enum.IntFlag):
    """Bits of `Status.flags`."""

    UNDERRUN = 1 << 0
    DRAINING = 1 << 1
    LIMIT_BLOCKED = 1 << 2


class JointFlag(enum.IntFlag):
    """Per-joint capability bits in INFO."""

    SOFT_LIMITS = 1 << 0
    REQUIRES_HOMING = 1 << 1
    CAN_HOME = 1 << 2
    HAS_MIN_SWITCH = 1 << 3
    HAS_MAX_SWITCH = 1 << 4


NO_JOINT = 0xFF
"""Joint byte meaning 'no particular joint' in EVENT frames."""


# --------------------------------------------------------------------------- framing
def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). Pass a previous result to continue."""
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    """COBS-encodes `data` (no trailing 0x00)."""
    out = bytearray([0])
    code_idx = 0
    code = 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx = len(out)
            out.append(0)
            code = 1
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code_idx = len(out)
                out.append(0)
                code = 1
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> Optional[bytes]:
    """Decodes COBS bytes (without the 0x00 delimiter). Returns `None` if malformed."""
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        code = data[i]
        i += 1
        if code == 0:
            return None
        for _ in range(code - 1):
            if i >= n or data[i] == 0:
                return None
            out.append(data[i])
            i += 1
        if code != 0xFF and i < n:
            out.append(0)
    return bytes(out)


def encode_frame(payload: bytes) -> bytes:
    """Builds a complete frame: CRC appended, COBS-encoded, 0x00 delimiter."""
    crc = crc16_ccitt(payload)
    return cobs_encode(payload + struct.pack("<H", crc)) + b"\x00"


class FrameDecoder:
    """Incremental frame receiver.

    Feed raw bytes, get back a list of valid payloads. Corrupt frames are counted in `errors`
    and skipped.
    """

    MAX_FRAME = 410  # kMaxEncodedFrame on the controller
    """Longest encoded frame accepted (`kMaxEncodedFrame` on the controller)."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.errors = 0

    def feed(self, data: bytes) -> List[bytes]:
        """Processes received bytes and returns every complete, valid payload in them."""
        frames = []
        for b in data:
            if b != 0:
                if len(self._buf) < self.MAX_FRAME:
                    self._buf.append(b)
                continue
            raw = bytes(self._buf)
            self._buf.clear()
            if not raw:
                continue
            decoded = cobs_decode(raw)
            if decoded is None or len(decoded) < 3:
                self.errors += 1
                continue
            payload, rx_crc = decoded[:-2], struct.unpack("<H", decoded[-2:])[0]
            if crc16_ccitt(payload) != rx_crc:
                self.errors += 1
                continue
            frames.append(payload)
        return frames


# --------------------------------------------------------------------------- messages
def ping(token: int) -> bytes:
    """PING payload. The controller answers with PONG carrying `token`."""
    return struct.pack("<BI", Msg.PING, token & 0xFFFFFFFF)


def get_info() -> bytes:
    """GET_INFO payload."""
    return bytes([Msg.GET_INFO])


def enable(on: bool) -> bytes:
    """ENABLE payload."""
    return struct.pack("<BB", Msg.ENABLE, 1 if on else 0)


def home(joint_mask: int = 0) -> bytes:
    """HOME payload. `joint_mask` 0 homes every homeable joint."""
    return struct.pack("<BB", Msg.HOME, joint_mask & 0xFF)


def set_position(mask: int, values: List[float]) -> bytes:
    """SET_POSITION payload: `values` for every joint, applied to joints in `mask`."""
    return struct.pack(f"<BB{len(values)}f", Msg.SET_POSITION, mask & 0xFF, *values)


def stop(drain: bool) -> bytes:
    """STOP payload."""
    return struct.pack("<BB", Msg.STOP, 1 if drain else 0)


def estop() -> bytes:
    """ESTOP payload."""
    return bytes([Msg.ESTOP])


def clear_alarm() -> bytes:
    """CLEAR_ALARM payload."""
    return bytes([Msg.CLEAR_ALARM])


def set_stream_period(period_us: int) -> bytes:
    """SET_STREAM_PERIOD payload."""
    return struct.pack("<BI", Msg.SET_STREAM_PERIOD, period_us)


def setpoint(seq: int, positions: List[float]) -> bytes:
    """SETPOINT payload: sequence number and an absolute position for every joint."""
    return struct.pack(f"<BH{len(positions)}f", Msg.SETPOINT, seq & 0xFFFF, *positions)


@dataclass
class JointInfo:
    """One joint's description from INFO. Positions and speeds are in joint units."""

    name: str
    flags: JointFlag
    min_position: float
    max_position: float
    max_velocity: float
    max_acceleration: float
    max_start_error: float

    @property
    def can_home(self) -> bool:
        """Homing is configured."""
        return bool(self.flags & JointFlag.CAN_HOME)

    @property
    def requires_homing(self) -> bool:
        """Streams are refused until the joint is homed."""
        return bool(self.flags & JointFlag.REQUIRES_HOMING)

    @property
    def soft_limits(self) -> bool:
        """Soft limits are enabled."""
        return bool(self.flags & JointFlag.SOFT_LIMITS)


@dataclass
class Info:
    """Controller description (INFO): protocol version, timing and joints. Times in µs."""

    protocol_version: int
    queue_capacity: int
    stream_prefill: int
    stream_period_us: int
    servo_period_us: int
    status_period_us: int
    watchdog_timeout_us: int
    joints: List[JointInfo] = field(default_factory=list)

    @property
    def joint_names(self) -> List[str]:
        """Joint names in order."""
        return [j.name for j in self.joints]


@dataclass
class Status:
    """Controller snapshot (STATUS), sent every 20 ms by default.

    `position` is the measured (step-counted) position and `velocity` the commanded velocity,
    per joint in joint units. `last_seq` is the newest setpoint taken from the buffer and
    `queue_level` the number still waiting. The `*_mask` fields have one bit per joint.
    """

    time_us: int
    state: State
    alarm: AlarmCode
    flags: StatusFlag
    last_seq: int
    queue_level: int
    enabled: bool
    homed_mask: int
    min_switch_mask: int
    max_switch_mask: int
    position: List[float]
    velocity: List[float]

    def homed(self, joint: int) -> bool:
        """Whether joint index `joint` is homed."""
        return bool(self.homed_mask >> joint & 1)


@dataclass
class Ack:
    """Acknowledgement of a command: its message id and the result."""

    command: int
    result: Result


@dataclass
class Event:
    """Asynchronous notification (EVENT). `joint` is `None` when no joint is involved; the
    meaning of `value` depends on `code` (an `AlarmCode` for ALARM_RAISED, a `Result` for
    SETPOINT_REJECTED)."""

    code: EventCode
    joint: Optional[int]
    value: float

    def describe(self) -> str:
        """Human-readable one-line description, e.g. `ALARM_RAISED joint=0 alarm=LIMIT_SWITCH`."""
        j = "" if self.joint is None else f" joint={self.joint}"
        extra = ""
        if self.code == EventCode.ALARM_RAISED:
            extra = f" alarm={AlarmCode(int(self.value)).name}"
        elif self.code == EventCode.SETPOINT_REJECTED:
            extra = f" reason={Result(int(self.value)).name}"
        else:
            extra = f" value={self.value:g}"
        return f"{self.code.name}{j}{extra}"


def _enum(cls, v):
    try:
        return cls(v)
    except ValueError:
        return v


def parse(payload: bytes):
    """Parse a controller->host payload into Info / Status / Ack / Event / ('pong', token)."""
    mid = payload[0]
    if mid == Msg.PONG:
        return ("pong", struct.unpack_from("<I", payload, 1)[0])
    if mid == Msg.ACK:
        return Ack(payload[1], _enum(Result, payload[2]))
    if mid == Msg.EVENT:
        code, joint, value = struct.unpack_from("<BBf", payload, 1)
        return Event(_enum(EventCode, code), None if joint == NO_JOINT else joint, value)
    if mid == Msg.STATUS:
        (t, state, alarm, flags, last_seq, qlvl, enabled, homed, minm, maxm, n) = struct.unpack_from(
            "<IBBHHBBBBBB", payload, 1)
        vals = struct.unpack_from(f"<{2 * n}f", payload, 1 + 16)
        return Status(t, _enum(State, state), _enum(AlarmCode, alarm), StatusFlag(flags), last_seq, qlvl,
                      bool(enabled), homed, minm, maxm, list(vals[0::2]), list(vals[1::2]))
    if mid == Msg.INFO:
        ver, n, qcap, prefill, period, servo, status_p, wd = struct.unpack_from("<BBBBIIII", payload, 1)
        off = 1 + 20
        joints = []
        for _ in range(n):
            ln = payload[off]
            name = payload[off + 1: off + 1 + ln].decode("ascii", "replace")
            off += 1 + ln
            flags, mn, mx, vmax, amax, start = struct.unpack_from("<B5f", payload, off)
            off += 21
            joints.append(JointInfo(name, JointFlag(flags), mn, mx, vmax, amax, start))
        return Info(ver, qcap, prefill, period, servo, status_p, wd, joints)
    return ("unknown", payload)
