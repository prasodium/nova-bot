"""Simulated scenarios and log replay."""
import json
from pathlib import Path

import pytest
import replay
import simulate
from firmware_sim import compiler

LOGS = sorted((Path(__file__).resolve().parents[1] / "logs").rglob("*.jsonl"))


@pytest.mark.skipif(compiler() is None, reason="needs a C++17 compiler")
@pytest.mark.parametrize("scenario", simulate.SCENARIOS, ids=lambda s: s.__name__)
def test_scenario_and_its_replay(scenario, tmp_path):
    results = simulate.run(scenario, tmp_path)
    assert [what for what, ok in results if not ok] == []
    assert replay.replay(tmp_path / f"{scenario.__name__}.jsonl")[2] == []


@pytest.mark.parametrize("log", LOGS, ids=lambda p: p.stem)
def test_committed_logs_replay_cleanly(log):
    assert replay.replay(log)[2] == []


def test_logs_are_committed():
    assert LOGS


def test_replay_notices_a_tampered_log(tmp_path):
    source = next(p for p in LOGS if p.stem == "estop_latches")
    lines = [json.loads(s) for s in source.read_text().splitlines()]
    stopped = [e for e in lines if e["kind"] == "command" and e["sent"]["action"] == "stop"]
    stopped[0]["sent"] = stopped[0]["requested"]
    bad = tmp_path / "bad.jsonl"
    bad.write_text("\n".join(map(json.dumps, lines)))
    assert replay.replay(bad)[2]


def test_replay_judges_safety_independently_of_the_guard(monkeypatch):
    """With the gate disabled, replay must report the motion as unsafe."""
    def allow_everything(self, cmd, now):
        self.last_verdict = {"decision": "proceed", "reason": ""}
        return cmd
    monkeypatch.setattr(replay.SafetyGate, "filter", allow_everything)
    log = next(p for p in LOGS if p.stem == "estop_latches")
    assert any("UNSAFE" in p for p in replay.replay(log)[2])
