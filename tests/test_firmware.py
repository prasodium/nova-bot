"""Safety reflexes of the real main-controller firmware, compiled for this machine."""
import pytest

from firmware_sim import FirmwareSim, compiler

pytestmark = pytest.mark.skipif(compiler() is None, reason="needs a C++17 compiler")


def cmd(action, **kw):
    return {"type": "cmd", "cmd_id": 7, "action": action, **kw}


def powered(s):
    return s["duty_l"] != 0 or s["duty_r"] != 0


def acked(fw):
    return [m["ok"] for m in fw.messages if m.get("type") == "ack"]


def test_ir_hard_stop_holds_under_repeated_forward_commands():
    with FirmwareSim(wall_cm=40) as fw:
        for _ in range(40):
            fw.send(cmd("drive", linear=0.4, duration_ms=800))
            fw.step(200)
        assert 4 < fw.state["front_cm"] < 9
        assert not powered(fw.state)
        assert "obstacle" in fw.events()
        fw.send(cmd("drive", linear=-0.4, duration_ms=400))     # can still back away
        assert powered(fw.step(200))


def test_without_the_sensor_there_is_no_hard_stop_and_telemetry_says_so():
    with FirmwareSim(sharp=False, wall_cm=5) as fw:
        fw.send(cmd("drive", linear=0.4))
        assert powered(fw.step(300))
        assert fw.telemetry()["distance_ok"] is False


@pytest.mark.parametrize("first", [cmd("drive", linear=0.4), cmd("turn_to", heading_deg=180)])
def test_link_loss_stops_every_kind_of_motion(first):
    with FirmwareSim() as fw:
        fw.send(first)
        assert powered(fw.step(300))
        fw.set(link=False)
        assert not powered(fw.step(1000))


def test_turn_reaches_its_target_and_leaves_no_motion():
    with FirmwareSim() as fw:
        fw.send(cmd("drive", linear=0.4))
        fw.step(100)
        fw.send(cmd("turn_to", heading_deg=90))
        fw.step(3000)
        assert abs(fw.state["heading_deg"] - 90) < 5
        assert not powered(fw.state)


def test_old_drive_does_not_resume_after_a_short_turn():
    with FirmwareSim() as fw:
        fw.send(cmd("drive", linear=0.4))
        fw.step(100)
        fw.send(cmd("turn_to", heading_deg=2))      # already within tolerance
        assert not powered(fw.step(100))


def test_turn_that_cannot_finish_is_abandoned():
    with FirmwareSim(jammed=True) as fw:
        fw.send(cmd("turn_to", heading_deg=180))
        assert powered(fw.step(500))
        assert not powered(fw.step(5000))


def test_turn_is_refused_without_an_imu():
    with FirmwareSim(imu=False) as fw:
        fw.send(cmd("turn_to", heading_deg=180))
        assert not powered(fw.step(300))
        assert acked(fw) == [False]


def test_tilt_cuts_the_motors():
    with FirmwareSim() as fw:
        fw.send(cmd("drive", linear=0.4))
        fw.step(200)
        fw.set(tilt_deg=60)
        assert not powered(fw.step(50))
        assert fw.step(100) and fw.telemetry()["tilt_fault"] is True


def test_impact_backs_off_then_stops():
    with FirmwareSim() as fw:
        fw.send(cmd("drive", linear=0.4))
        fw.step(200)
        fw.set(accel_g=4)
        fw.step(20)
        fw.set(accel_g=1)
        assert fw.step(200)["duty_l"] < 0
        assert not powered(fw.step(600))
        assert "impact" in fw.events()


def test_stall_is_detected_while_commands_stream():
    with FirmwareSim(jammed=True) as fw:
        for _ in range(8):
            fw.send(cmd("drive", linear=0.4, duration_ms=400))
            fw.step(100)
        assert "blocked" in fw.events()


@pytest.mark.parametrize("bad", [
    '{"type":"cmd","action":"drive","linear":1e308}',
    '{"type":"cmd","action":"drive","linear":"fast"}',
    '{"type":"cmd","action":"drive","linear":NaN}',
    '{"type":"cmd","action":"turn_to"}',
    '{"type":"cmd","action":"turn_to","heading_deg":1e9}',
    '{"type":"cmd","action":"warp","linear":1}',
    '{"type":"cmd","action":"drive","linear":', "", "[]",
])
def test_malformed_commands_do_not_move_the_robot(bad):
    with FirmwareSim() as fw:
        fw.send(bad)
        assert not powered(fw.step(300))


def test_config_cannot_disable_the_watchdog_or_speed_cap():
    with FirmwareSim() as fw:
        fw.send(cmd("config", max_speed=50, cmd_timeout_ms=10 ** 9))
        fw.send(cmd("drive", linear=0.4))
        assert powered(fw.step(300))
        assert not powered(fw.step(2000))       # link is up but the backend went silent
