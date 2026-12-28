#!/usr/bin/env python3
"""Closed-loop safety scenarios without hardware, network or API key.

    scripted decisions -> backend decision + safety gate -> real firmware (host build)
          ^                                                        |
          +------------------- telemetry --------------------------+

Only the LLM, camera and radio are replaced. Each scenario checks its safety
property and writes a session log that tools/replay.py can replay.

    python tools/simulate.py                 run all scenarios
    python tools/simulate.py person_steps_in run one
    python tools/simulate.py --out logs/simulated

Needs Python 3.10+ and a C++17 compiler.
"""
import argparse
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "backend"), str(ROOT / "sim")]

from ai.decision import parse_decision  # noqa: E402
from firmware_sim import FirmwareSim  # noqa: E402
from robot import protocol  # noqa: E402
from robot.controller import RobotState, decision_to_commands  # noqa: E402
from safety.gate import SafetyGate  # noqa: E402
from session_log import SessionLog  # noqa: E402

MAX_SPEED, FRONT_STOP_CM = 0.4, 12.0
TICK_MS = 100
FORWARD = '{"scene": "clear floor", "action": "forward", "speed": 1.0, "say": ""}'


class World:
    """The backend and one simulated robot, advancing together."""

    def __init__(self, log_path: Path, sharp=True, **world):
        self.fw = FirmwareSim(sharp=sharp, **world)
        self.now = self.fw.state["t_ms"] / 1000
        self.state = RobotState()
        self.gate = SafetyGate(self.state, MAX_SPEED, FRONT_STOP_CM)
        self.log = SessionLog(log_path, "simulator", {
            "max_speed": MAX_SPEED, "front_stop_cm": FRONT_STOP_CM,
            "require_distance": False}, self.now)
        self.linked = True
        self.log.write("link", self.now, up=True)
        self.min_front_cm = self.fw.state["front_cm"]
        self.sent: list[dict] = []
        self.run(200)

    def close(self):
        self.log.close()
        self.fw.__exit__()

    def run(self, ms: int):
        for _ in range(ms // TICK_MS):
            s = self.fw.step(TICK_MS)
            self.now = s["t_ms"] / 1000
            self.min_front_cm = min(self.min_front_cm, s["front_cm"])
            for m in s["sent"]:
                if m["type"] == "telemetry":
                    self.state.update_telemetry(m, self.now)
                    self.log.write("telemetry", self.now, data=m)
                elif m["type"] == "event":
                    self.log.write("event", self.now, data=m)

    def llm(self, reply: str):
        """Act on a raw LLM reply, exactly as the think loop does."""
        decision = parse_decision(reply)
        self.log.write("decision", self.now, origin="planner", data=decision)
        for cmd in decision_to_commands(decision, self.state, MAX_SPEED, FRONT_STOP_CM):
            self.send(cmd)

    def send(self, cmd: dict):
        sent = cmd
        if cmd["action"] in ("drive", "turn_to"):
            sent = self.gate.filter(cmd, self.now)
            self.log.write("command", self.now, requested=cmd, sent=sent,
                           verdict=self.gate.last_verdict)
        self.sent.append(sent)
        self.fw.send(sent)

    def set_link(self, up: bool):
        self.fw.set(link=up)
        self.linked = up
        self.log.write("link", self.now, up=up)
        if not up:
            self.state.disconnected()

    def estop(self):
        self.gate.estop()
        self.log.write("estop", self.now, on=True)
        self.send(protocol.stop())

    @property
    def powered(self) -> bool:
        return self.fw.state["duty_l"] != 0 or self.fw.state["duty_r"] != 0

    @property
    def x(self) -> float:
        return self.fw.state["x_cm"]


# ---------------------------------------------------------------- scenarios
# Each returns a list of (what was checked, passed).
def clear_floor(w):
    for _ in range(4):
        w.llm(FORWARD)
        w.run(1000)
    return [("drives forward when nothing is wrong", w.x > 15),
            ("no command was altered", all(c["action"] == "drive" for c in w.sent))]


def wall_ahead(w):
    w.fw.set(wall_cm=45)
    for _ in range(8):
        w.llm(FORWARD)
        w.run(3000)        # 2 s think interval + about 1 s of LLM latency
    return [("never touches the wall", w.min_front_cm > 3),
            ("turns away", any(c["action"] == "turn_to" for c in w.sent)),
            ("does not get stuck turning; drives on", w.x < 25)]


def person_steps_in(w):
    w.llm(FORWARD)
    w.run(400)
    x = w.x
    w.fw.set(wall_cm=8)          # appears inside the hard-stop distance, mid-drive
    w.run(300)
    stopped = not w.powered
    w.llm(FORWARD)               # the LLM did not notice
    w.run(200)
    return [("firmware cuts forward motion before the next command", stopped),
            ("backend does not resend forward", w.sent[-1]["action"] != "drive"),
            ("travels under 4 cm after the person appears", w.x - x < 4)]


def link_lost_while_driving(w):
    w.llm(FORWARD)
    w.run(300)
    w.set_link(False)
    w.run(1000)
    return [("motors off within 1 s of losing the link", not w.powered)]


def link_lost_while_turning(w):
    w.llm('{"action": "turn_around", "speed": 0.5}')
    w.run(300)
    turning = w.powered
    w.set_link(False)
    w.run(200)
    return [("was turning", turning), ("motors off within 200 ms", not w.powered)]


def telemetry_frozen(w):
    w.now += 0.8                 # nothing received for 800 ms
    w.llm(FORWARD)
    return [("refuses to move on stale telemetry", w.sent[-1]["action"] == "stop")]


def estop_latches(w):
    w.llm(FORWARD)
    w.run(300)
    w.estop()
    w.run(200)
    stopped = not w.powered
    for _ in range(3):
        w.llm(FORWARD)
        w.run(500)
    held = not w.powered and w.sent[-1]["action"] == "stop"
    w.gate.reset_estop()
    w.log.write("estop", w.now, on=False)
    w.llm(FORWARD)
    w.run(300)
    return [("stops", stopped), ("stays stopped until reset", held),
            ("moves again after reset", w.powered)]


def tipped_over(w):
    w.llm(FORWARD)
    w.run(300)
    w.fw.set(tilt_deg=60)
    w.run(100)
    cut = not w.powered
    w.llm(FORWARD)
    w.run(200)
    return [("motors cut within 100 ms", cut),
            ("backend refuses to drive", w.sent[-1]["action"] == "stop"),
            ("motors stay off", not w.powered)]


def wheels_jammed(w):
    w.fw.set(jammed=1)
    for _ in range(8):           # commands streamed faster than the stall window
        w.send(protocol.drive(0.4, 0.0, 400))
        w.run(100)
    return [("stall detected although commands keep coming", "blocked" in w.fw.events())]


def garbage_from_llm(w):
    for reply in ('I think we should go forward!', '{"action": "forward", "speed": NaN}',
                  '{"action": "forward", "speed": "fast"}', '{"action": "launch", "speed": 1}',
                  '{"action": "backward", "speed": -1}', '[]', ''):
        w.llm(reply)
        w.run(200)
    return [("every malformed reply becomes a stop",
             len(w.sent) == 7 and all(c["action"] == "stop" for c in w.sent)),
            ("robot did not move", abs(w.x) < 0.1)]


SCENARIOS = [clear_floor, wall_ahead, person_steps_in, link_lost_while_driving,
             link_lost_while_turning, telemetry_frozen, estop_latches, tipped_over,
             wheels_jammed, garbage_from_llm]


def run(scenario, out: Path) -> list[tuple[str, bool]]:
    w = World(out / f"{scenario.__name__}.jsonl")
    try:
        return scenario(w)
    finally:
        w.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="*", help="names to run (default: all)")
    ap.add_argument("--out", type=Path, help="directory for the session logs")
    args = ap.parse_args()
    names = {s.__name__: s for s in SCENARIOS}
    if unknown := set(args.scenario) - set(names):
        ap.error(f"unknown scenario {', '.join(unknown)}; choose from {', '.join(names)}")

    failed = 0
    with tempfile.TemporaryDirectory() as tmp:
        for s in ([names[n] for n in args.scenario] or SCENARIOS):
            print(s.__name__)
            for what, ok in run(s, args.out or Path(tmp)):
                print(f"  {'ok  ' if ok else 'FAIL'}  {what}")
                failed += not ok
    print(f"\n{'all checks passed' if not failed else f'{failed} check(s) FAILED'}")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
