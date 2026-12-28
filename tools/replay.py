#!/usr/bin/env python3
"""Replay session logs through the backend's decision and safety code, offline.

    python tools/replay.py logs/simulated/*.jsonl
    python tools/replay.py -v logs/simulated/person_steps_in.jsonl

Needs only Python 3.10+: no ESP32, camera, network, API key or packages. The
LLM's recorded decisions are taken from the log; everything after them is
recomputed with the current code. For every command the replay checks that
  1. the same decision still leads to the same requested command,
  2. the safety gate still returns the same command as in the log,
  3. independently of the gate's own rules, no unsafe motion went out.
Exits with 1 if any check fails.
"""
import argparse
import json
import sys
from collections import Counter, deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "backend"))

from robot.controller import RobotState, decision_to_commands  # noqa: E402
from safety.gate import MOTION, SafetyGate  # noqa: E402


def same(a: dict, b: dict) -> bool:
    return {**a, "cmd_id": 0} == {**b, "cmd_id": 0}


def unsafe(cmd: dict, telemetry: dict, age_ms: float | None, linked: bool, estop: bool,
           config: dict) -> str | None:
    """Plain restatement of the safety claims, not sharing code with the guard."""
    if cmd["action"] not in MOTION or (cmd["action"] == "drive"
                                       and cmd["linear"] == 0 and cmd["angular"] == 0):
        return None
    if estop:
        return "motion while the e-stop is latched"
    if not linked:
        return "motion without a link"
    if age_ms is None or age_ms > 500:
        return "motion on stale telemetry"
    if telemetry.get("tilt_fault"):
        return "motion with a tilt fault"
    if cmd["action"] == "drive":
        if max(abs(cmd["linear"]), abs(cmd["angular"])) > config["max_speed"] + 1e-9:
            return "faster than the speed limit"
        if cmd["linear"] > 0 and telemetry.get("blocked"):
            return "forward while blocked"
        if (cmd["linear"] > 0 and telemetry.get("distance_ok", True)
                and telemetry.get("distance_cm", 999) < config["front_stop_cm"]):
            return "forward into an obstacle"
    return None


def replay(path: Path, verbose: bool = False) -> tuple[dict, Counter, list[str]]:
    lines = [json.loads(s) for s in path.read_text(encoding="utf-8").splitlines() if s.strip()]
    if not lines or lines[0].get("kind") != "header" or lines[0].get("format") != 1:
        raise ValueError(f"{path}: not a session log")
    header, config = lines[0], lines[0]["config"]
    state = RobotState()
    gate = SafetyGate(state, config["max_speed"], config["front_stop_cm"],
                      config["require_distance"])
    linked, telemetry_ms = False, None
    counts, problems, expected = Counter(), [], deque()

    for n, e in enumerate(lines[1:], start=2):
        now, kind = e["t_ms"] / 1000, e["kind"]
        counts[kind] += 1
        note = ""
        if kind == "telemetry":
            state.update_telemetry(e["data"], now)
            telemetry_ms = e["t_ms"]
        elif kind == "link":
            linked = e["up"]
            if not linked:
                state.disconnected()
                telemetry_ms = None
        elif kind == "estop":
            gate.estop() if e["on"] else gate.reset_estop()
            note = "latched" if e["on"] else "reset"
        elif kind == "decision":
            expected = deque(c for c in decision_to_commands(
                e["data"], state, config["max_speed"], config["front_stop_cm"])
                if c["action"] in MOTION)
            note = f"{e['data'].get('action')} at {e['data'].get('speed')}"
        elif kind == "command":
            if expected and not same(want := expected.popleft(), e["requested"]):
                problems.append(f"line {n}: decision now gives {want}, log has {e['requested']}")
            got = gate.filter(e["requested"], now)
            if not same(got, e["sent"]):
                problems.append(f"line {n}: gate now gives {got}, log has {e['sent']}")
            age = None if telemetry_ms is None else e["t_ms"] - telemetry_ms
            if why := unsafe(got, state.telemetry, age, linked, gate.estopped, config):
                problems.append(f"line {n}: UNSAFE: {why}: {got}")
            v = gate.last_verdict
            counts[f"gate:{v['decision']}"] += 1
            note = f"{e['requested']['action']} -> {got['action']}  {v['reason']}"
        if verbose and note:
            print(f"  {e['t_ms']:>8.0f} ms  {kind:<9} {note}")
    return header, counts, problems


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", type=Path)
    ap.add_argument("-v", "--verbose", action="store_true", help="print each decision")
    args = ap.parse_args()
    bad = 0
    for path in args.logs:
        if args.verbose:
            print(path.name)
        header, c, problems = replay(path, args.verbose)
        print(f"{'FAIL' if problems else 'ok  '} {path.name}  [{header['source']}]  "
              f"{c['telemetry']} telemetry, {c['decision']} decisions, {c['command']} commands "
              f"({c['gate:proceed']} passed, {c['gate:limit']} limited, {c['gate:stop']} stopped)")
        for p in problems:
            print(f"     {p}")
        bad += bool(problems)
    return 1 if bad else 0


if __name__ == "__main__":
    raise SystemExit(main())
