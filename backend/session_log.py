"""Session recording: one JSON object per line, replayable with tools/replay.py.

    {"t_ms": 0, "kind": "header", "source": "robot", "config": {...}}
    {"t_ms": .., "kind": "telemetry", "data": {...}}          as received
    {"t_ms": .., "kind": "event", "data": {...}}              as received
    {"t_ms": .., "kind": "link", "up": true|false}
    {"t_ms": .., "kind": "estop", "on": true|false}
    {"t_ms": .., "kind": "decision", "origin": "planner"|"voice"|"chat", "data": {...}}
    {"t_ms": .., "kind": "command", "requested": {...}, "sent": {...}, "verdict": {...}}

`source` is "robot" for a real session and "simulator" for tools/simulate.py.
Standard library only.
"""
import json
import time
from pathlib import Path


class SessionLog:
    def __init__(self, path: Path, source: str, config: dict, now: float):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path, self._t0 = path, now
        self._f = path.open("w", encoding="utf-8")
        self.write("header", now, format=1, source=source, config=config)

    def write(self, kind: str, now: float, **fields):
        line = {"t_ms": round((now - self._t0) * 1000, 1), "kind": kind, **fields}
        self._f.write(json.dumps(line) + "\n")
        self._f.flush()

    def close(self):
        self._f.close()


def session_path(directory: str) -> Path:
    return Path(directory) / time.strftime("session-%Y%m%d-%H%M%S.jsonl")
