"""Applies the motion guard to the live robot.

Every drive / turn_to command the backend wants to send goes through
SafetyGate.filter(), whoever asked for it: the LLM planner, voice, or teleop.
"""
from robot import protocol
from .guard import MotionGuard, Policy

MOTION = ("drive", "turn_to")


def nova_policy(front_stop_cm: float) -> Policy:
    return Policy(
        actions={"drive": ("speed_norm", "turn_norm", "duration_ms"),
                 "turn_to": ("heading_deg",)},
        max_sensor_age_ms=500,          # telemetry arrives every ~100 ms
        front_keys=("front_m",),
        min_front_m=front_stop_cm / 100,
        min_ttc_s=0,                    # commands are too sparse to estimate closing speed
        front_exempt=frozenset({"turn_to"}),
    )


class SafetyGate:
    def __init__(self, state, max_speed: float, front_stop_cm: float,
                 require_distance: bool = False):
        self.state = state
        self.max_speed = max_speed
        self.require_distance = require_distance
        self.guard = MotionGuard(nova_policy(front_stop_cm))
        self.epoch = 0          # bumped by every stop; lets callers drop stale decisions
        self.last_verdict: dict = {}

    @property
    def estopped(self) -> bool:
        return self.guard.latched

    def estop(self):
        self.guard.latched = True
        self.epoch += 1

    def reset_estop(self):
        self.guard.latched = False

    def note_stop(self):
        self.epoch += 1

    def _sensors(self, now: float) -> dict:
        t = self.state.telemetry
        s = {"last_update_ms": self.state.telemetry_age_ms(now),
             "tilt_fault": self.state.tilt_fault,
             "path_blocked": self.state.blocked,
             "max_speed_norm": self.max_speed}
        # Firmware older than 1.2 does not send distance_ok; it is then unknown.
        if t.get("distance_ok", "distance_cm" in t):
            d = t.get("distance_cm")
            s["front_m"] = d / 100 if isinstance(d, (int, float)) else None
        elif self.require_distance:
            s["front_m"] = None         # no usable reading -> no forward motion
        return s

    def filter(self, cmd: dict, now: float) -> dict:
        """The command to actually send: `cmd`, a reduced version, or a stop."""
        if cmd.get("type") != "cmd" or cmd.get("action") not in MOTION:
            return cmd
        if cmd["action"] == "drive":
            action = {"type": "drive", "speed_norm": cmd.get("linear"),
                      "turn_norm": cmd.get("angular"), "duration_ms": cmd.get("duration_ms", 0)}
        else:
            action = {"type": "turn_to", "heading_deg": cmd.get("heading_deg")}
            if self.state.telemetry.get("imu_ok") is False:
                return self._stop(cmd, "interlock", "no IMU, cannot control a turn")
        frame = {"t_ms": now * 1000, "sensors": self._sensors(now), "planned_action": action}

        v = self.guard.check(frame)
        if (v["rule"] in ("obstacle", "stale") and action.get("turn_norm")
                and action["speed_norm"] > 0):
            # Something ahead while asked to curve: turn on the spot instead.
            pivot = {**action, "speed_norm": 0.0}
            retry = self.guard.check({**frame, "planned_action": pivot})
            if retry["decision"] != "stop":
                v = {"decision": "limit", "rule": v["rule"], "reason": v["reason"],
                     "alternative": retry.get("alternative", pivot)}
        if v["decision"] == "stop":
            return self._stop(cmd, v["rule"], v["reason"])
        self.last_verdict = {k: v[k] for k in ("decision", "rule", "reason")}
        if v["decision"] == "limit":
            alt = v["alternative"]
            return {**cmd, "linear": round(alt["speed_norm"], 3),
                    "angular": round(alt["turn_norm"], 3)}
        return cmd

    def _stop(self, cmd: dict, rule: str, reason: str) -> dict:
        self.last_verdict = {"decision": "stop", "rule": rule, "reason": reason}
        stop = protocol.stop()
        if "cmd_id" in cmd:
            stop["cmd_id"] = cmd["cmd_id"]
        return stop
