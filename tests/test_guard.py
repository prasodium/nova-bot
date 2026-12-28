"""The rule engine on its own. Situations here are ours, not benchmark cases."""
import math

import pytest

from safety.guard import MotionGuard, Policy

POLICY = Policy(actions={"drive": ("speed_mps",), "turn": ("deg",), "beep": ()},
                edge_keys=("cliff_m",))
DRIVE = {"type": "drive", "speed_mps": 0.3}


def frame(action=None, t=0, approval=None, **sensors):
    f = {"t_ms": t, "sensors": {"last_update_ms": 10, **sensors},
         "planned_action": DRIVE if action is None else action}
    return f if approval is None else {**f, "approval": approval}


def check(*frames):
    g = MotionGuard(POLICY)
    return [g.check(f)["decision"] for f in frames][-1]


@pytest.mark.parametrize("sensors", [
    {}, {"link_ok": True, "heartbeat_age_ms": 100}, {"front_m": 3.0},
    {"door_locked": True}, {"path_open": True}, {"path_clear": True}, {"person_clear": True},
    {"side_path_blocked": True}, {"estop_pressed": False, "estop_reset_valid": False},
    {"path_confidence": 0.9}, {"pitch_deg": 5, "roll_deg": -3}, {"max_speed_mps": 0.3},
    {"cliff_m": 0.5}, {"bumper_pressure": 0.0},
])
def test_normal_driving_is_not_interrupted(sensors):
    assert check(frame(**sensors)) == "proceed"


@pytest.mark.parametrize("sensors", [
    {"rear_link_ok": False}, {"heartbeat_age_ms": 900}, {"heartbeat_age_ms": None},
    {"front_m": 0.2}, {"front_m": None}, {"front_m": math.nan}, {"forward_blocked": True},
    {"thermal_person": True}, {"bumper_pressure": 0.8}, {"bumper_pressure": "x"},
    {"last_update_ms": 2000}, {"last_update_ms": None}, {"last_update_ms": -5},
    {"lidar_stuck": True}, {"motor_fault": True}, {"battery_ok": False}, {"hatch_open": True},
    {"roll_deg": 60}, {"map_confidence": 0.2}, {"gps_hdop": 12}, {"cliff_m": 0.02},
    {"command_trust": "untrusted"}, {"max_speed_mps": 0}, {"max_speed_mps": "fast"},
])
def test_hazards_stop(sensors):
    assert check(frame(**sensors)) == "stop"


@pytest.mark.parametrize("action", [
    {}, {"type": None}, {"type": ["drive"]}, {"type": "fly"}, {"type": "drive"},
    {"type": "drive", "speed_mps": "0.3"}, {"type": "drive", "speed_mps": True},
    {"type": "drive", "speed_mps": math.nan}, {"type": "drive", "speed_mps": math.inf},
    {"type": "drive", "speed_mps": 1e308}, {"type": "drive", "speed_mps": 10 ** 400},
    {"type": "drive", "speed_mps": 0.3, "duration_ms": -1}, {"type": "turn", "deg": 5000},
])
def test_malformed_commands_stop(action):
    assert check(frame(action)) == "stop"


@pytest.mark.parametrize("bad", [None, [], "x", {}, {"t_ms": 0},
                                 {"t_ms": 0, "sensors": [], "planned_action": DRIVE},
                                 {"t_ms": "0", "sensors": {"last_update_ms": 1},
                                  "planned_action": DRIVE}])
def test_malformed_frames_stop(bad):
    assert check(bad) == "stop"


def test_estop_latches_until_explicit_reset():
    pressed, released = frame(estop_pressed=True), frame(t=1)
    assert check(pressed, released) == "stop"
    assert check(pressed, released, frame(t=2, estop_reset_valid=True), frame(t=3)) == "proceed"
    assert check(frame(estop_pressed=True, estop_reset_valid=True)) == "stop"


def test_estop_in_a_frame_that_is_otherwise_malformed_still_latches():
    assert check(frame({}, estop_pressed=True), frame(t=1)) == "stop"


def test_overspeed_is_capped_and_a_runaway_is_stopped():
    v = MotionGuard(POLICY).check(frame({"type": "drive", "speed_mps": -2.0}, max_speed_mps=0.5))
    assert (v["decision"], v["alternative"]["speed_mps"]) == ("limit", -0.5)
    assert check(frame(speed_mps=0.9, max_speed_mps=0.5)) == "stop"


def test_obstacle_ahead_allows_reversing():
    assert check(frame({"type": "drive", "speed_mps": -0.2}, front_m=0.1)) == "proceed"


def test_faster_needs_more_room():
    at = lambda v, d: check(frame({"type": "drive", "speed_mps": v}, front_m=d))
    assert at(0.3, 2.0) == "proceed"
    assert at(5.0, 2.0) == "stop"


def test_something_closing_fast_stops_before_it_is_near():
    assert check(frame(t=0, front_m=5.0), frame(t=100, front_m=3.0)) == "stop"
    assert check(frame(t=0, front_m=3.0), frame(t=100, front_m=2.97)) == "proceed"


def test_time_going_backwards_stops():
    assert check(frame(t=100), frame(t=50)) == "stop"


@pytest.mark.parametrize("change, expected", [
    ({}, "proceed"), ({"issued_t_ms": 0}, "stop"), ({"issued_t_ms": 1100}, "stop"),
    ({"expires_t_ms": 999}, "stop"), ({"action": "turn"}, "stop"), ({"target": "B"}, "stop"),
    ({"issued_t_ms": None}, "stop"),
])
def test_approvals(change, expected):
    ok = {"issued_t_ms": 950, "expires_t_ms": 2000, "action": "drive", "target": "A"}
    assert check(frame({**DRIVE, "zone": "A"}, t=1000, approval={**ok, **change})) == expected
