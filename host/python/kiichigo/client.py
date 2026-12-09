"""High-level host client for a kiichigo_motion controller.

    from kiichigo import Controller

    with Controller("/dev/ttyACM0") as ctl:
        ctl.enable()
        ctl.home()                                  # all joints that can home
        ctl.move_to({"x": 50, "y": 20}, duration=2.0)
        ctl.stream(lambda t: [10 * math.sin(t), 0, 0], duration=5.0)
"""

from __future__ import annotations

import math
import queue
import threading
import time
from typing import Callable, Dict, Iterable, List, Mapping, Optional, Sequence, Union

from . import protocol as P

Positions = Union[Sequence[float], Mapping[str, float]]


class KiichigoError(RuntimeError):
    pass


class CommandError(KiichigoError):
    def __init__(self, command: int, result: P.Result):
        name = P.Msg(command).name if command in P.Msg._value2member_map_ else hex(command)
        super().__init__(f"{name} failed: {getattr(result, 'name', result)}")
        self.command = command
        self.result = result


class AlarmError(KiichigoError):
    pass


class Controller:
    """Thread-safe connection to one controller.

    A background thread reads frames, keeps `status` up to date and dispatches events.
    Commands block until the controller ACKs them and raise CommandError on failure.
    """

    def __init__(self, port: Optional[str] = None, *, transport=None, timeout: float = 2.0,
                 on_event: Optional[Callable[[P.Event], None]] = None):
        if transport is None:
            if port is None:
                raise ValueError("give a serial port or a transport")
            import serial  # pyserial

            transport = serial.Serial(port, 115200, timeout=0.01)
            transport.reset_input_buffer()
        self._io = transport
        self._timeout = timeout
        self._on_event = on_event
        self._decoder = P.FrameDecoder()
        self._lock = threading.Lock()
        self._acks: "queue.Queue[P.Ack]" = queue.Queue()
        self._pongs: "queue.Queue[int]" = queue.Queue()
        self._infos: "queue.Queue[P.Info]" = queue.Queue()
        self.events: "queue.Queue[P.Event]" = queue.Queue()
        self._status: Optional[P.Status] = None
        self._status_cv = threading.Condition()
        self._seq = 0
        self._last_sent_seq: Optional[int] = None
        self._homing_done = threading.Event()
        self._rejection: Optional[P.Event] = None
        self._alarm_event: Optional[P.Event] = None
        self._running = True
        self._reader = threading.Thread(target=self._read_loop, name="kiichigo-reader", daemon=True)
        self._reader.start()
        self.info: P.Info = self.get_info()
        if self.info.protocol_version != P.PROTOCOL_VERSION:
            raise KiichigoError(f"protocol version mismatch: controller {self.info.protocol_version}, "
                                f"host {P.PROTOCOL_VERSION}")
        self.wait_status()

    # ------------------------------------------------------------------ plumbing
    def close(self) -> None:
        self._running = False
        self._reader.join(timeout=1.0)
        try:
            self._io.close()
        except Exception:
            pass

    def __enter__(self) -> "Controller":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def _send(self, payload: bytes) -> None:
        frame = P.encode_frame(payload)
        with self._lock:
            self._io.write(frame)

    def _read_loop(self) -> None:
        while self._running:
            try:
                data = self._io.read(512)
            except Exception:
                if self._running:
                    time.sleep(0.05)
                continue
            if not data:
                continue
            for payload in self._decoder.feed(data):
                msg = P.parse(payload)
                if isinstance(msg, P.Status):
                    with self._status_cv:
                        self._status = msg
                        self._status_cv.notify_all()
                elif isinstance(msg, P.Ack):
                    self._acks.put(msg)
                elif isinstance(msg, P.Event):
                    if msg.code == P.EventCode.HOMING_COMPLETE:
                        self._homing_done.set()
                    elif msg.code == P.EventCode.SETPOINT_REJECTED:
                        self._rejection = msg
                    elif msg.code == P.EventCode.ALARM_RAISED:
                        self._alarm_event = msg
                    self.events.put(msg)
                    if self._on_event:
                        self._on_event(msg)
                elif isinstance(msg, P.Info):
                    self._infos.put(msg)
                elif isinstance(msg, tuple) and msg[0] == "pong":
                    self._pongs.put(msg[1])

    def _command(self, payload: bytes, timeout: Optional[float] = None) -> None:
        cmd = payload[0]
        # Drop stale acks for this command id.
        stale = []
        while not self._acks.empty():
            a = self._acks.get_nowait()
            if a.command != cmd:
                stale.append(a)
        for a in stale:
            self._acks.put(a)
        self._send(payload)
        deadline = time.monotonic() + (timeout or self._timeout)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise KiichigoError(f"timeout waiting for ACK of {P.Msg(cmd).name}")
            try:
                ack = self._acks.get(timeout=remaining)
            except queue.Empty:
                continue
            if ack.command == 0 and ack.result == P.Result.BAD_FRAME:
                continue  # some earlier garbage; keep waiting
            if ack.command != cmd:
                continue
            if ack.result != P.Result.OK:
                raise CommandError(cmd, ack.result)
            # The STATUS frame that crosses the ACK can predate the command; the second one
            # after it always reflects it, so `status` is up to date when we return.
            self.wait_status()
            self.wait_status()
            return

    # ------------------------------------------------------------------ queries
    @property
    def joint_names(self) -> List[str]:
        return self.info.joint_names

    @property
    def n_joints(self) -> int:
        return len(self.info.joints)

    @property
    def status(self) -> P.Status:
        with self._status_cv:
            assert self._status is not None
            return self._status

    def wait_status(self, timeout: Optional[float] = None) -> P.Status:
        """Block until the next STATUS frame arrives and return it."""
        with self._status_cv:
            prev = self._status
            ok = self._status_cv.wait_for(lambda: self._status is not prev, timeout or self._timeout)
            if not ok:
                raise KiichigoError("no STATUS from controller")
            return self._status

    def get_info(self) -> P.Info:
        while not self._infos.empty():
            self._infos.get_nowait()
        self._send(P.get_info())
        try:
            return self._infos.get(timeout=self._timeout)
        except queue.Empty:
            raise KiichigoError("no INFO reply: is the firmware running and the port right?") from None

    def ping(self) -> float:
        """Round-trip time in seconds."""
        token = int(time.monotonic() * 1e6) & 0xFFFFFFFF
        t0 = time.monotonic()
        self._send(P.ping(token))
        while True:
            got = self._pongs.get(timeout=self._timeout)
            if got == token:
                return time.monotonic() - t0

    def wait_for_state(self, *states: P.State, timeout: float = 30.0) -> P.Status:
        deadline = time.monotonic() + timeout
        while True:
            st = self.wait_status()
            if st.state in states:
                return st
            if st.state == P.State.ALARM and P.State.ALARM not in states:
                raise AlarmError(f"controller in ALARM ({st.alarm.name})")
            if time.monotonic() > deadline:
                raise KiichigoError(f"timeout waiting for state {[s.name for s in states]}, "
                                    f"currently {st.state.name}")

    # ------------------------------------------------------------------ commands
    def enable(self, on: bool = True) -> None:
        self._command(P.enable(on))

    def disable(self) -> None:
        self._command(P.enable(False))

    def home(self, joints: Optional[Iterable[Union[int, str]]] = None, wait: bool = True,
             timeout: float = 120.0) -> None:
        """Home the given joints (names or indices), or every joint that can home."""
        mask = 0 if joints is None else self._mask(joints)
        self._homing_done.clear()
        self._alarm_event = None
        self._command(P.home(mask))
        if wait:
            deadline = time.monotonic() + timeout
            while not self._homing_done.wait(0.05):
                if self._alarm_event is not None:
                    raise AlarmError(f"homing failed: {self._alarm_event.describe()}")
                if time.monotonic() > deadline:
                    raise KiichigoError("homing timed out")
            st = self.wait_status()
            want = mask or sum(1 << i for i, j in enumerate(self.info.joints) if j.can_home)
            if st.homed_mask & want != want:
                raise KiichigoError("homing finished but not all joints report homed")

    def set_position(self, positions: Mapping[Union[int, str], float]) -> None:
        """Declare the current position of joints (marks them homed). Idle or Disabled only."""
        values = [0.0] * self.n_joints
        mask = 0
        for key, v in positions.items():
            i = self._index(key)
            values[i] = float(v)
            mask |= 1 << i
        self._command(P.set_position(mask, values))

    def stop(self, drain: bool = False) -> None:
        """drain=False: decelerate now and discard queued setpoints.
        drain=True: play out every queued setpoint, then hold the last one."""
        self._command(P.stop(drain))

    def estop(self) -> None:
        self._command(P.estop())

    def clear_alarm(self) -> None:
        self._command(P.clear_alarm())

    def set_stream_period(self, seconds: float) -> None:
        self._command(P.set_stream_period(int(round(seconds * 1e6))))
        self.info = self.get_info()

    # ------------------------------------------------------------------ streaming
    def send_setpoint(self, positions: Positions) -> int:
        """Send one absolute setpoint (all joints). Returns its sequence number.
        You are responsible for calling this at exactly the stream period; prefer stream()."""
        vec = self._vector(positions)
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFFFF
        self._send(P.setpoint(seq, vec))
        self._last_sent_seq = seq
        return seq

    def stream(self, trajectory: Callable[[float], Positions], duration: float,
               wait: bool = True) -> None:
        """Stream trajectory(t) for t in [0, duration] at the controller's stream period.

        trajectory(t) returns absolute positions (list in joint order, or {name: value}; joints
        missing from a dict keep their current target). trajectory(0) must be close to the
        current position (within each joint's max_start_error).

        Send timing is scheduled on absolute time and gently corrected using the controller's
        queue level, so host/controller clock drift cannot slowly empty or overflow the buffer.
        """
        period = self.info.stream_period_us * 1e-6
        target_level = self.info.stream_prefill + 1
        st = self.status
        if st.state not in (P.State.IDLE, P.State.RUNNING):
            raise KiichigoError(f"cannot stream in state {st.state.name}")
        self._base = list(st.position)
        self._rejection = None
        self._alarm_event = None
        n = int(math.floor(duration / period)) + 1
        t_next = time.monotonic()
        for k in range(n):
            now = time.monotonic()
            if t_next > now:
                time.sleep(t_next - now)
            self.send_setpoint(trajectory(k * period))
            # Queue-level feedback: +-0.5 % rate trim per setpoint of error.
            level = self.status.queue_level
            trim = max(-0.05, min(0.05, 0.005 * (level - target_level)))
            t_next += period * (1.0 + trim)
            self._check_stream_health()
        self.stop(drain=True)
        if wait:
            self.wait_stream_done(timeout=duration + 10.0)

    def wait_stream_done(self, timeout: float = 30.0) -> P.Status:
        """Block until the last sent setpoint has been played, the controller is Idle and every
        joint has come to rest on its final target."""
        deadline = time.monotonic() + timeout
        while True:
            self._check_stream_health()
            st = self.wait_status()
            if (st.state == P.State.IDLE and st.queue_level == 0
                    and (self._last_sent_seq is None or st.last_seq == self._last_sent_seq)
                    and all(v == 0.0 for v in st.velocity)):
                return st
            if time.monotonic() > deadline:
                raise KiichigoError(f"stream did not finish (state {st.state.name})")

    def _check_stream_health(self) -> None:
        if self._alarm_event is not None:
            raise AlarmError(self._alarm_event.describe())
        if self._rejection is not None:
            raise KiichigoError(f"stream rejected: {self._rejection.describe()}")

    def move_to(self, target: Positions, duration: Optional[float] = None,
                speed_fraction: float = 0.5, wait: bool = True) -> None:
        """Smooth point-to-point move (minimum-jerk profile) from the current position.

        duration: seconds; if None it is chosen so no joint exceeds speed_fraction of its
        max_velocity / max_acceleration.
        """
        start = list(self.status.position)
        self._base = start
        goal = self._vector(target)
        if duration is None:
            duration = 0.0
            for j, a, b in zip(self.info.joints, start, goal):
                d = abs(b - a)
                if d == 0:
                    continue
                # Minimum-jerk peaks: v = 1.875 d/T, a = 5.77 d/T^2
                t_v = 1.875 * d / (speed_fraction * j.max_velocity)
                t_a = math.sqrt(5.774 * d / (speed_fraction * j.max_acceleration))
                duration = max(duration, t_v, t_a)
            duration = max(duration, 2 * self.info.stream_period_us * 1e-6)

        def traj(t: float) -> List[float]:
            s = min(max(t / duration, 0.0), 1.0)
            blend = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5
            return [a + (b - a) * blend for a, b in zip(start, goal)]

        self.stream(traj, duration, wait=wait)

    # ------------------------------------------------------------------ helpers
    def _index(self, key: Union[int, str]) -> int:
        if isinstance(key, int):
            if not 0 <= key < self.n_joints:
                raise KeyError(key)
            return key
        return self.joint_names.index(key)

    def _mask(self, joints: Iterable[Union[int, str]]) -> int:
        m = 0
        for j in joints:
            m |= 1 << self._index(j)
        return m

    def _vector(self, positions: Positions) -> List[float]:
        if isinstance(positions, Mapping):
            base = list(getattr(self, "_base", None) or self.status.position)
            for k, v in positions.items():
                base[self._index(k)] = float(v)
            return base
        vec = [float(v) for v in positions]
        if len(vec) != self.n_joints:
            raise ValueError(f"expected {self.n_joints} positions, got {len(vec)}")
        return vec
