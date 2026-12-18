"""Python host library for kiichigo_motion controllers."""

__version__ = "2.0.0"   # the project's version; must match project() in the top CMakeLists.txt

from .client import AlarmError, CommandError, Controller, KiichigoError
from .protocol import AlarmCode, Event, EventCode, Info, Result, State, Status

__all__ = [
    "__version__",
    "Controller", "KiichigoError", "CommandError", "AlarmError",
    "State", "AlarmCode", "Result", "EventCode", "Event", "Status", "Info",
]
