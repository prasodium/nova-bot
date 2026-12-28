#!/usr/bin/env python3
"""Run the safety scenarios and write them as one interactive HTML animation.

    python tools/visualize.py                 writes docs/simulation.html
    python tools/visualize.py --out my.html

Open the file in any browser; it needs no server or network.
Needs Python 3.10+ and a C++17 compiler, like tools/simulate.py.
"""
import argparse
import json
import tempfile
from pathlib import Path

import simulate

ROOT = Path(__file__).resolve().parents[1]
TITLES = {
    "clear_floor": "Clear floor", "wall_ahead": "Wall ahead",
    "person_steps_in": "Person steps in", "link_lost_while_driving": "Link lost while driving",
    "link_lost_while_turning": "Link lost while turning", "telemetry_frozen": "Telemetry frozen",
    "estop_latches": "Emergency stop", "tipped_over": "Tipped over",
    "wheels_jammed": "Wheels jammed", "garbage_from_llm": "Garbage from the AI",
}


class TracedWorld(simulate.World):
    """simulate.World that also keeps what the animation needs."""
    last = None

    def __init__(self, *args, **kwargs):
        TracedWorld.last = self
        self.frames, self.notes, self.wall_cm = [], [], None
        super().__init__(*args, **kwargs)
        self._fw_set, self.fw.set = self.fw.set, self._traced_set

    def note(self, text: str, css_class: str = ""):
        self.notes.append([len(self.frames), text, css_class])

    def _traced_set(self, **world):
        if "wall_cm" in world:
            self.wall_cm = self.x + world["wall_cm"]
            self.note(f"Obstacle placed {world['wall_cm']:g} cm ahead")
        if "tilt_deg" in world:
            self.note(f"Robot tipped to {world['tilt_deg']:g}°")
        if "jammed" in world:
            self.note("Wheels jammed")
        self._fw_set(**world)

    def run(self, ms: int):
        for _ in range(ms // simulate.TICK_MS):
            super().run(simulate.TICK_MS)
            s, t = self.fw.state, self.fw.telemetry()
            pose = [round(s[k], 2) for k in ("x_cm", "y_cm", "heading_deg", "duty_l", "duty_r")]
            self.frames.append(pose + [self.wall_cm, int(self.linked), int(self.gate.estopped),
                                       int(bool(t.get("blocked"))), int(bool(t.get("tilt_fault")))])

    def llm(self, reply: str):
        shown = json.loads(reply)["action"] if len(reply) > 48 else reply or "(empty)"
        self.note(f"AI replies: {shown}")
        super().llm(reply)

    def send(self, cmd: dict):
        super().send(cmd)
        sent = self.sent[-1]
        text = {"drive": f"drive {sent.get('linear', 0):+.2f}",
                "turn_to": f"turn to {sent.get('heading_deg', 0):.0f}°"}.get(sent["action"], "STOP")
        why = "" if sent == cmd else f" (gate: {self.gate.last_verdict['reason']})"
        self.note(f"Sent to robot: {text}{why}", "s" if text == "STOP" else "c")

    def set_link(self, up: bool):
        self.note("Link restored" if up else "Link lost", "" if up else "s")
        super().set_link(up)

    def estop(self):
        self.note("E-stop pressed", "s")
        super().estop()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=ROOT / "docs/simulation.html")
    args = ap.parse_args()
    simulate.World = TracedWorld
    data, failed = [], []
    with tempfile.TemporaryDirectory() as tmp:
        for scenario in simulate.SCENARIOS:
            name = scenario.__name__
            checks = simulate.run(scenario, Path(tmp))
            failed += [f"{name}: {what}" for what, ok in checks if not ok]
            w = TracedWorld.last
            data.append({"n": TITLES.get(name, name), "f": w.frames, "e": w.notes,
                         "c": [what for what, _ in checks]})
    if failed:              # the page says "Checks passed"; never write it otherwise
        print("not written, checks failed:\n  " + "\n  ".join(failed))
        return 1
    page = (ROOT / "sim/viewer.html").read_text(encoding="utf-8")
    args.out.write_text(page.replace("__DATA__", json.dumps(data, ensure_ascii=False)),
                        encoding="utf-8")
    print(f"wrote {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
