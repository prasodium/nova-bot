"""Decision -> command translation and the gate, as the live backend uses them."""
import math

import pytest

from robot import protocol
from robot.controller import RobotState, decision_to_commands
from safety.gate import SafetyGate

GOOD = {"distance_cm": 35.0, "distance_ok": True, "imu_ok": True, "blocked": False,
        "tilt_fault": False, "heading_deg": 0.0}


def robot(require_distance=False, **telemetry):
    state = RobotState()
    state.update_telemetry({**GOOD, **telemetry}, now=10.0)
    return SafetyGate(state, 0.4, 12.0, require_distance)


def drive(gate, linear, angular=0.0, now=10.1):
    c = gate.filter(protocol.drive(linear, angular, 400), now)
    return (c["linear"], c["angular"]) if c["action"] == "drive" else c["action"]


def test_normal_drive_passes_unchanged():
    cmd = protocol.drive(0.3, 0.1, 400)
    assert robot().filter(cmd, 10.1) == cmd


def test_speed_is_capped():
    assert drive(robot(), 1.0, -1.0) == (0.4, -0.4)


@pytest.mark.parametrize("telemetry", [{"distance_cm": 5.0}, {"blocked": True}])
def test_obstacle_ahead(telemetry):
    g = robot(**telemetry)
    assert drive(g, 0.3) == "stop"
    assert drive(g, 0.1, 0.3) == (0.0, 0.3)        # curve becomes a turn on the spot
    assert drive(g, -0.3) == (-0.3, 0.0)           # reversing away is fine
    assert g.filter(protocol.turn_to(180), 10.1)["action"] == "turn_to"


def test_stale_or_missing_telemetry_stops_everything():
    assert drive(robot(), 0.3, now=11.0) == "stop"
    assert drive(SafetyGate(RobotState(), 0.4, 12.0), 0.3) == "stop"
    g = robot()
    g.state.disconnected()
    assert g.filter(protocol.turn_to(180), 10.1)["action"] == "stop"


def test_tilt_and_missing_imu():
    assert drive(robot(tilt_fault=True), -0.3) == "stop"
    assert robot(imu_ok=False).filter(protocol.turn_to(90), 10.1)["action"] == "stop"


def test_robot_without_distance_sensor():
    absent = {"distance_ok": False, "distance_cm": 35.0}
    assert drive(robot(**absent), 0.3) == (0.3, 0.0)
    strict = robot(require_distance=True, **absent)
    assert drive(strict, 0.3) == "stop"
    assert drive(strict, -0.3) == (-0.3, 0.0)


def test_estop_latches():
    g = robot()
    g.estop()
    assert drive(g, 0.3) == "stop"
    assert g.filter(protocol.mood("sad"), 10.1)["action"] == "mood"
    g.reset_estop()
    assert drive(g, 0.3) == (0.3, 0.0)


@pytest.mark.parametrize("speed", [math.nan, math.inf, -1, "fast", None])
@pytest.mark.parametrize("action", ["forward", "backward", "left"])
def test_bad_llm_speed_is_a_stop(action, speed):
    """Notably backward at -1 used to become a forward drive past the obstacle check."""
    cmds = decision_to_commands({"action": action, "speed": speed}, robot().state, 0.4, 12.0)
    assert [c["action"] for c in cmds] == ["stop"]
