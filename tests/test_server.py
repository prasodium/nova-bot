"""The live server's control paths. No robot, camera or API key; the LLM is a stub."""
import asyncio
import json
import time

import pytest

pytest.importorskip("fastapi")
pytest.importorskip("openai")
pytest.importorskip("numpy")
from fastapi.testclient import TestClient  # noqa: E402

import server  # noqa: E402

GOOD = {"type": "telemetry", "distance_cm": 35.0, "distance_ok": True, "imu_ok": True,
        "blocked": False, "tilt_fault": False, "heading_deg": 0.0}


class FakeRobot:
    def __init__(self):
        self.actions = []

    async def send_text(self, text):
        self.actions.append(json.loads(text)["action"])

    async def send_bytes(self, _):
        pass


@pytest.fixture
def robot(monkeypatch):
    fake = FakeRobot()
    monkeypatch.setattr(server, "robot_ws", fake)
    monkeypatch.setattr(server.config, "THINK_INTERVAL_S", 0.0)
    monkeypatch.setattr(server.config, "WAKE_REQUIRED", True)
    monkeypatch.setattr(server.config, "ROBOT_NAME", "Nova")
    async def no_speech(text):
        return None
    monkeypatch.setattr(server.tts, "synthesize", no_speech)
    server.gate.reset_estop()
    server.state.autonomous = False
    server.state.update_telemetry(GOOD, time.monotonic())
    yield fake
    server.gate.reset_estop()
    server.state.autonomous = False


def think_with(monkeypatch, during):
    """One think tick in which `during` runs while the LLM is still answering."""
    async def frame():
        return b"jpeg"

    async def decide(*_):
        await during()
        return {"action": "forward", "speed": 1.0, "say": ""}

    monkeypatch.setattr(server.vision, "grab_frame", frame)
    monkeypatch.setattr(server.planner, "decide", decide)

    async def main():
        server.state.autonomous = True
        task = asyncio.create_task(server.think_loop())
        await asyncio.sleep(0.05)
        task.cancel()
    asyncio.run(main())


async def nothing():
    server.state.update_telemetry(GOOD, time.monotonic())


def test_think_loop_drives(robot, monkeypatch):
    think_with(monkeypatch, nothing)
    assert "drive" in robot.actions


@pytest.mark.parametrize("halt", [server.manual_stop, server.estop,
                                  lambda: server.set_autonomy({"on": False}),
                                  lambda: server.handle_utterance("Nova, stop")])
def test_decision_made_before_a_stop_is_dropped(robot, monkeypatch, halt):
    async def stop_midway():
        await halt()
    think_with(monkeypatch, stop_midway)
    assert "stop" in robot.actions
    first_stop = robot.actions.index("stop")
    # Voice "stop" leaves autonomy on, but each decision in flight is still dropped.
    assert "drive" not in robot.actions[first_stop:]


@pytest.mark.parametrize("phrase", ["Nova, stop", "Nova stop, you make me dizzy",
                                    "Nova, don't be angry, stop!"])
def test_spoken_stop_is_sent_first(robot, phrase):
    asyncio.run(server.handle_utterance(phrase))
    assert robot.actions[0] == "stop"


def test_estop_over_http(robot):
    c = TestClient(server.app)          # no lifespan: think loop not started
    assert c.post("/drive", json={"linear": 0.3}).json()["cmd"]["action"] == "drive"
    c.post("/estop")
    r = c.post("/drive", json={"linear": 0.3}).json()
    assert r["safety"]["rule"] == "estop"
    assert c.get("/status").json()["estop"] is True
    asyncio.run(server.handle_utterance("Nova, go forward"))
    assert robot.actions.count("drive") == 1
    c.post("/estop/reset")
    c.post("/drive", json={"linear": 0.3})
    assert robot.actions.count("drive") == 2


@pytest.mark.parametrize("body", [{"linear": "nan"}, {"linear": "fast"}, {"linear": None},
                                  {"linear": 0.3, "duration_ms": "inf"}])
def test_malformed_drive_request_stops_the_robot(robot, body):
    assert TestClient(server.app).post("/drive", json=body).status_code == 422
    assert robot.actions == ["stop"]


def test_real_websocket_session_is_recorded_and_replays(monkeypatch, tmp_path):
    import replay
    monkeypatch.setattr(server.config, "RECORD_SESSION", True)
    monkeypatch.setattr(server.config, "RECORD_DIR", str(tmp_path))
    with TestClient(server.app) as c:
        with c.websocket_connect("/ws/robot") as ws:
            assert ws.receive_json()["action"] == "config"
            ws.send_json(GOOD)
            while not c.get("/status").json()["telemetry"]:
                time.sleep(0.01)
            for body in ({"linear": 0.3}, {"linear": 0.9, "angular": 0.1}):
                c.post("/drive", json=body)
                assert ws.receive_json()["action"] == "drive"
        while c.get("/status").json()["robot_connected"]:
            time.sleep(0.01)
    log, = tmp_path.glob("*.jsonl")
    header, counts, problems = replay.replay(log)
    assert (header["source"], problems) == ("robot", [])
    assert (counts["command"], counts["gate:limit"]) == (2, 1)
