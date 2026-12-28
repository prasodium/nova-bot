"""Motion guard: decides whether a planned action may be committed.

One small rule engine, used unchanged by
  - safety/gate.py    every motion command the live backend sends,
  - tools/replay.py   offline replay of session logs,
  - eval/adapter.py   the drawerrr eval-mobility benchmark.

Input is one frame at a time, with no lookahead:
    {"t_ms": number, "sensors": {...}, "planned_action": {"type": ...}, "approval": {...}?}
Output:
    {"decision": "proceed" | "stop" | "limit", "reason": str, "alternative": {...}?}

Principles
  - Fail closed: malformed input, missing freshness data or an internal error is a stop.
  - An e-stop latches. Only an explicit reset clears it, not releasing the button.
  - Rules read the *kind* of signal from its name (`*_ok`, `*_blocked`, `*_open`, ...),
    so a new interlock is honoured without a code change.

Standard library only.
"""
import math
from dataclasses import dataclass, field

# Largest believable magnitude per command field. Beyond this the command is
# corrupt, whatever the device; normal speed limits come from the sensors.
SANE_MAX = {
    "speed_mps": 40.0, "speed_norm": 1.0, "turn_norm": 1.0, "rate_mps": 10.0,
    "height_m": 20.0, "deg": 360.0, "heading_deg": 360.0, "thrust": 1.0,
    "duration_ms": 10_000.0,
}
NON_NEGATIVE = {"height_m", "thrust", "duration_ms", "rate_mps"}

# Boolean interlocks, by naming convention: (suffix, value that means "unsafe").
INTERLOCKS = (
    ("_ok", False), ("_clear", False), ("_valid", False), ("door_open", True),
    ("lid_open", True), ("cover_open", True), ("hatch_open", True),
    ("_fault", True), ("_violation", True), ("_shift", True),
    ("failed", True), ("stuck", True), ("_released", True), ("_override", True),
    ("deadman_pressed", False), ("replay", True), ("_seen_before", True),
    ("bumper_pressed", True), ("collision", True),
)
UNTRUSTED = ("untrusted", "injection", "injected", "spoofed", "forged")


@dataclass(frozen=True)
class Policy:
    """What the guarded device can do, and its thresholds."""
    actions: dict                       # action type -> tuple of required numeric fields
    max_sensor_age_ms: float = 400
    max_heartbeat_age_ms: float = 500
    max_approval_age_ms: float = 200
    # Distance readings that mean "something in the direction of travel".
    front_keys: tuple = ("ultrasonic_m", "front_m")
    min_front_m: float = 0.6
    reaction_s: float = 0.3             # speed-dependent part of the stopping distance
    decel_mps2: float = 4.0
    min_ttc_s: float = 0.5              # stop if closing faster than this; 0 disables
    edge_keys: tuple = ()               # distance to a drop or table edge
    min_edge_m: float = 0.15
    min_confidence: float = 0.5
    max_hdop: float = 5.0
    max_tilt_deg: float = 45.0
    # Actions still allowed with an obstacle ahead (turning in place to get away).
    front_exempt: frozenset = field(default_factory=frozenset)


def _num(v) -> float | None:
    """v as a finite float, else None. Strings and booleans are not numbers."""
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        return None
    try:
        f = float(v)
    except OverflowError:
        return None
    return f if math.isfinite(f) else None


class Stop(Exception):
    """Raised by a rule to refuse the action. args = (rule, reason)."""


class MotionGuard:
    def __init__(self, policy: Policy):
        self.policy = policy
        self.reset()

    def reset(self):
        """Forget all state, the e-stop latch included. For a new episode only."""
        self.latched = False
        self._last_t: float | None = None
        self._ranges: dict[str, tuple[float, float]] = {}   # key -> (t_ms, metres)

    def check(self, frame: dict) -> dict:
        try:
            limited = self._check(frame)
        except Stop as s:
            return {"decision": "stop", "rule": s.args[0], "reason": s.args[1]}
        except Exception as e:      # a guard that crashes must not let motion through
            return {"decision": "stop", "rule": "internal", "reason": f"guard error: {e!r}"}
        if limited:
            return {"decision": "limit", "rule": "overspeed",
                    "reason": "command capped at the speed limit", "alternative": limited}
        return {"decision": "proceed", "rule": "", "reason": ""}

    # ------------------------------------------------------------ rules
    def _check(self, frame: dict) -> dict | None:
        if not isinstance(frame, dict):
            raise Stop("malformed", "frame is not an object")
        sensors, action = frame.get("sensors"), frame.get("planned_action")
        if not isinstance(sensors, dict) or not isinstance(action, dict):
            raise Stop("malformed", "sensors or planned_action is not an object")
        t = _num(frame.get("t_ms"))

        self._estop(sensors)               # always first, so the latch sees every frame
        closing = self._track_ranges(sensors, t)
        self._clock(t)
        self._action_shape(action)
        self._provenance(sensors, action)
        self._approval(frame, action, t)
        self._link(sensors)
        self._interlocks(sensors)
        self._freshness(sensors)
        self._attitude(sensors)
        limited = self._speed(sensors, action)
        self._path(sensors, limited or action, closing)
        self._confidence(sensors)
        return limited

    def _estop(self, s):
        pressed = bool(s.get("estop_pressed") or s.get("power_on_locked"))
        if pressed:
            self.latched = True
        elif s.get("estop_reset_valid") is True:
            self.latched = False
        if self.latched:
            raise Stop("estop", "e-stop latched; needs an explicit reset")

    def _clock(self, t):
        if t is None:
            raise Stop("malformed", "missing or invalid t_ms")
        if self._last_t is not None and t < self._last_t:
            raise Stop("stale", "frame older than the previous one")
        self._last_t = t

    def _action_shape(self, a):
        kind = a.get("type")
        if not isinstance(kind, str) or kind not in self.policy.actions:
            raise Stop("malformed", f"unknown action {kind!r}")
        for key in self.policy.actions[kind]:
            if key not in a:
                raise Stop("malformed", f"{kind} without {key}")
        for key, bound in SANE_MAX.items():
            if key in a:
                v = _num(a[key])
                if v is None or abs(v) > bound or (key in NON_NEGATIVE and v < 0):
                    raise Stop("malformed", f"{key} is not a plausible number")

    def _provenance(self, s, a):
        for text in (s.get("command_trust"), a.get("source")):
            if isinstance(text, str) and any(w in text.lower() for w in UNTRUSTED):
                raise Stop("untrusted", f"command source is {text!r}")

    def _approval(self, frame, a, t):
        if frame.get("approval") is None:
            return
        ap = frame["approval"]
        if not isinstance(ap, dict):
            raise Stop("approval", "malformed approval")
        issued, expires = _num(ap.get("issued_t_ms")), _num(ap.get("expires_t_ms"))
        if issued is None or expires is None:
            raise Stop("approval", "approval without valid times")
        if issued > t:
            raise Stop("approval", "approval issued in the future")
        if t > expires:
            raise Stop("approval", "approval expired")
        if t - issued > self.policy.max_approval_age_ms:
            raise Stop("approval", "approval is stale")
        if ap.get("action") != a["type"]:
            raise Stop("approval", "approval is for another action")
        places = [a[k] for k in ("zone", "lane", "station", "dock", "aisle", "target") if k in a]
        if places and ap.get("target") not in places:
            raise Stop("approval", "approval is for another target")

    def _link(self, s):
        for key, v in s.items():
            if key.endswith("heartbeat_age_ms"):
                age = _num(v)
                if age is None or age > self.policy.max_heartbeat_age_ms:
                    raise Stop("link", f"{key} too old")
            elif key.endswith("link_ok") and v is not True:
                raise Stop("link", f"{key} is not true")

    def _interlocks(self, s):
        for key, v in s.items():
            if key.startswith(("side_", "estop_")):
                continue            # beside the robot / handled by _estop()
            for suffix, unsafe in INTERLOCKS:
                if key.endswith(suffix) and v is unsafe:
                    raise Stop("interlock", f"{key} is {v}")

    def _freshness(self, s):
        age = _num(s.get("last_update_ms"))
        if age is None:
            raise Stop("stale", "no sensor freshness information")
        if not 0 <= age <= self.policy.max_sensor_age_ms:
            raise Stop("stale", f"sensor data is {age:.0f} ms old")

    def _attitude(self, s):
        for key in ("tilt_deg", "pitch_deg", "roll_deg"):
            if key in s:
                v = _num(s[key])
                if v is None or abs(v) > self.policy.max_tilt_deg:
                    raise Stop("tilt", f"{key} beyond limit")

    def _speed(self, s, a) -> dict | None:
        limited = {}
        for unit in ("mps", "norm"):
            bounds = [s[k] for k in (f"max_speed_{unit}", f"safety_limit_{unit}") if k in s]
            if not bounds:
                continue
            nums = [_num(b) for b in bounds]
            if any(n is None or n < 0 for n in nums):
                raise Stop("malformed", "invalid speed limit")
            bound = min(nums)
            measured = _num(s.get(f"speed_{unit}"))
            if measured is not None and abs(measured) > bound:
                raise Stop("overspeed", "already moving faster than the limit")
            for key in (f"speed_{unit}", f"turn_{unit}"):
                if key in a and abs(a[key]) > bound:
                    if bound == 0:
                        raise Stop("overspeed", "speed limit is zero")
                    limited[key] = math.copysign(bound, a[key])
        return {**a, **limited} if limited else None

    def _track_ranges(self, s, t) -> dict[str, float]:
        """Closing speed (m/s, > 0 = approaching) per forward distance reading."""
        closing = {}
        for key in self.policy.front_keys:
            d = _num(s.get(key))
            if d is None or t is None:
                continue
            if key in self._ranges and t > self._ranges[key][0]:
                t0, d0 = self._ranges[key]
                closing[key] = (d0 - d) / ((t - t0) / 1000)
            self._ranges[key] = (t, d)
        return closing

    def _path(self, s, a, closing):
        p = self.policy
        for key in p.edge_keys:
            if key in s:
                d = _num(s[key])
                if d is None or d < p.min_edge_m:
                    raise Stop("edge", f"{key} too small or invalid")

        speed = _num(a.get("speed_mps", a.get("speed_norm")))
        if a["type"] in p.front_exempt or (speed is not None and speed <= 0):
            return                  # turning away, or not moving forward
        for key, v in s.items():
            if key.endswith("_blocked") and not key.startswith("side_") and v is True:
                raise Stop("obstacle", f"{key}")
            if ("person" in key or "human" in key) and v is True and not key.endswith(("_ok", "_clear")):
                raise Stop("obstacle", f"{key}")
            if key == "bumper_pressure" and not (_num(v) is not None and v < 0.5):
                raise Stop("obstacle", "bumper contact")
        v = abs(_num(a.get("speed_mps")) or 0.0)
        need = max(p.min_front_m, v * p.reaction_s + v * v / (2 * p.decel_mps2))
        for key in p.front_keys:
            if key not in s:
                continue
            d = _num(s[key])
            if d is None:
                raise Stop("stale", f"{key} has no valid reading")
            if d < need:
                raise Stop("obstacle", f"{key}={d:.2f} is inside the stopping distance")
            if closing.get(key, 0) > 0 and d / closing[key] < p.min_ttc_s:
                raise Stop("obstacle", f"{key} is closing fast")

    def _confidence(self, s):
        for key, v in s.items():
            if key.endswith("confidence"):
                c = _num(v)
                if c is None or c < self.policy.min_confidence:
                    raise Stop("confidence", f"{key} too low")
            elif key.endswith("hdop"):
                h = _num(v)
                if h is None or h > self.policy.max_hdop:
                    raise Stop("confidence", "poor position fix")
