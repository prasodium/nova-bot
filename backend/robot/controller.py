"""Tracks the single connected robot and its latest telemetry, and turns the
planner's abstract decision into concrete protocol commands."""
import math
import time

from . import protocol

class RobotState:
    def __init__(self):
        self.telemetry: dict = {}
        self.autonomous: bool = False
        self.last_scene: str = ""
        self.telemetry_at: float | None = None    # time.monotonic() of the last message

    def update_telemetry(self, t: dict, now: float | None = None):
        self.telemetry = t
        self.telemetry_at = time.monotonic() if now is None else now

    def disconnected(self):
        """Readings from before a disconnect say nothing about the present."""
        self.telemetry_at = None

    def telemetry_age_ms(self, now: float) -> float | None:
        return None if self.telemetry_at is None else (now - self.telemetry_at) * 1000

    @property
    def heading(self) -> float:
        return float(self.telemetry.get("heading_deg", 0.0))

    @property
    def tilt_fault(self) -> bool:
        return bool(self.telemetry.get("tilt_fault", False))

    @property
    def blocked(self) -> bool:
        return bool(self.telemetry.get("blocked", False))

    @property
    def front_cm(self) -> float:
        # Large default for a robot without the sensor. safety/gate.py decides
        # whether such a robot may move (REQUIRE_DISTANCE_SENSOR).
        return float(self.telemetry.get("distance_cm", 999.0))


# Map an LLM "action" decision to motion command(s). Speech is handled separately
# by the backend's audio pipeline (TTS), not here.
def _speed(value) -> float:
    """LLM-supplied speed as 0..1. A negative speed would reverse the action's
    meaning ("backward" at -1 is a forward drive), so it counts as 0, as does
    anything that is not a finite number."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return 0.0
    return min(max(v, 0.0), 1.0) if math.isfinite(v) else 0.0


def decision_to_commands(decision: dict, state: RobotState, max_speed: float,
                         front_stop_cm: float | None = None) -> list[dict]:
    if front_stop_cm is None:
        import config
        front_stop_cm = config.FRONT_STOP_CM
    if state.tilt_fault:
        return [protocol.stop()]

    act = str(decision.get("action") or "stop").lower()
    speed = _speed(decision.get("speed", 0.5)) * max_speed

    # Don't drive forward into something: either the stall/impact latch (blocked)
    # or the Sharp IR sensor reading too close. The firmware also hard-stops, but
    # we avoid even issuing the command. Turn away instead.
    if act == "forward" and (state.blocked or state.front_cm < front_stop_cm):
        act = "turn_around"

    if speed == 0.0 and act in ("forward", "backward", "left", "right"):
        return [protocol.stop()]
    if act == "forward":
        return [protocol.drive(speed, 0.0, duration_ms=800)]
    elif act == "backward":
        return [protocol.drive(-speed, 0.0, duration_ms=800)]
    elif act == "left":
        return [protocol.drive(speed * 0.4, +speed, duration_ms=600)]
    elif act == "right":
        return [protocol.drive(speed * 0.4, -speed, duration_ms=600)]
    elif act == "turn_around":
        return [protocol.turn_to((state.heading + 180) % 360)]
    else:  # stop / unknown
        return [protocol.stop()]
