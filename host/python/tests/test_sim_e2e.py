"""End-to-end test of the Python client against the real C++ core running in kiichigo_sim.

    cmake -S tests -B build-tests && cmake --build build-tests
    KIICHIGO_SIM=build-tests/kiichigo_sim python3 -m pytest host/python/tests -v
"""

import math
import os
import subprocess
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from kiichigo import AlarmError, CommandError, Controller, KiichigoError, State  # noqa: E402
from kiichigo import protocol as P  # noqa: E402

SIM = os.environ.get("KIICHIGO_SIM")
pytestmark = pytest.mark.skipif(not SIM, reason="set KIICHIGO_SIM to the kiichigo_sim binary")


@pytest.fixture()
def ctl():
    proc = subprocess.Popen([SIM], stdout=subprocess.PIPE, text=True)
    port = proc.stdout.readline().split(":", 1)[1].strip()
    c = Controller(port)
    yield c
    c.close()
    proc.terminate()
    proc.wait(timeout=5)


def test_info_and_ping(ctl):
    assert ctl.joint_names == ["x", "y", "z"]
    assert ctl.ping() < 0.5
    assert ctl.status.state == State.DISABLED


def test_stream_rejected_until_homed(ctl):
    ctl.enable()
    with pytest.raises(KiichigoError, match="NOT_HOMED"):
        ctl.move_to({"x": 1.0}, duration=0.2)


def test_home_then_moves(ctl):
    ctl.enable()
    ctl.home()
    st = ctl.status
    assert st.homed_mask == 0b111
    # Rests backoff away from the switches (x/y resolution is 0.075 mm per step).
    assert st.position == pytest.approx([5.0, 5.0, 1.0], abs=0.04)

    ctl.move_to({"x": 40.0, "y": 25.0, "z": 3.0})
    assert ctl.status.position == pytest.approx([40.0, 25.0, 3.0], abs=0.08)

    # A streamed circle ending back at the start.
    def circle(t):
        a = 2 * math.pi * min(t / 2.0, 1.0)
        return [40.0 - 10 + 10 * math.cos(a), 25.0 + 10 * math.sin(a), 3.0]

    ctl.move_to(circle(0), duration=0.5)
    ctl.stream(circle, duration=2.0)
    assert ctl.status.position == pytest.approx(circle(2.0), abs=0.08)


def test_soft_limit_and_estop(ctl):
    ctl.enable()
    ctl.home()
    ctl.move_to({"x": -50.0}, duration=1.0)      # below min_position 1 -> clamped
    assert ctl.status.position[0] == pytest.approx(1.0, abs=0.08)
    events = []
    while not ctl.events.empty():
        events.append(ctl.events.get_nowait().code)
    assert P.EventCode.SOFT_LIMIT_CLAMPED in events

    ctl.estop()
    assert ctl.wait_for_state(State.ALARM).alarm == P.AlarmCode.ESTOP
    with pytest.raises(CommandError):
        ctl.home()  # not allowed in ALARM
    ctl.clear_alarm()
    assert ctl.wait_for_state(State.IDLE).state == State.IDLE


def test_watchdog_on_host_silence(ctl):
    ctl.enable()
    ctl.home()
    start = ctl.status.position
    for k in range(20):  # start a stream, then go silent without STOP
        ctl.send_setpoint([start[0] + 0.1 * k, start[1], start[2]])
        time.sleep(ctl.info.stream_period_us * 1e-6)
    time.sleep(0.5)
    codes = []
    while not ctl.events.empty():
        codes.append(ctl.events.get_nowait().code)
    assert P.EventCode.WATCHDOG_STOP in codes
    assert ctl.wait_for_state(State.IDLE).state == State.IDLE
