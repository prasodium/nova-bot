"""Build and drive the host build of the main-controller firmware.

Needs only Python and a C++17 compiler (g++ or clang++); no ESP32, no network.
"""
import json
import os
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"
FIRMWARE = Path(os.getenv("NOVA_FIRMWARE_DIR", ROOT / "firmware/main_controller"))
UNITS = ("main", "motors", "encoders", "imu", "distance", "comms")


def compiler() -> str | None:
    return os.getenv("CXX") or shutil.which("g++") or shutil.which("clang++")


def build(sharp: bool = True) -> Path:
    """Compile the firmware for this machine. `sharp` sets ENABLE_SHARP."""
    out = SIM / "build" / f"firmware_{'sharp' if sharp else 'nosharp'}"
    sources = [FIRMWARE / "src" / f"{u}.cpp" for u in UNITS] + [SIM / "firmware_host.cpp"]
    inputs = [*sources, *(FIRMWARE / "src").glob("*.h"), *(FIRMWARE / "include").glob("*.h"),
              *(SIM / "shims").glob("*.h")]
    if out.exists() and out.stat().st_mtime > max(p.stat().st_mtime for p in inputs):
        return out
    cxx = compiler()
    if cxx is None:
        raise RuntimeError("the simulator needs a C++17 compiler (g++ or clang++)")
    out.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([cxx, "-std=c++17", "-O1", "-w", f"-DENABLE_SHARP={int(sharp)}",
                    "-I", SIM / "shims", "-I", SIM / "third_party",
                    "-I", FIRMWARE / "include", "-I", FIRMWARE / "src",
                    *sources, "-o", out], check=True)
    return out


class FirmwareSim:
    """One simulated robot. Use as a context manager."""

    def __init__(self, sharp: bool = True, **world):
        self.proc = subprocess.Popen([build(sharp)], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True)
        self.messages: list[dict] = []     # everything the firmware has sent
        self.state: dict = {}
        self.set(**world)
        self.step(1)                       # boot + IMU calibration

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.proc.stdin.close()
        self.proc.wait(timeout=5)
        self.proc.stdout.close()

    def _write(self, line: str):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    def set(self, **world):
        """wall_cm (ahead of the robot now), accel_g, tilt_deg, jammed, link, imu."""
        for key, value in world.items():
            self._write(f"set {key} {float(value)}")

    def send(self, cmd: dict | str):
        self._write("cmd " + (cmd if isinstance(cmd, str) else json.dumps(cmd)))

    def step(self, ms: int = 20) -> dict:
        self._write(f"step {ms}")
        line = self.proc.stdout.readline()
        if not line:
            raise RuntimeError("firmware simulator exited")
        self.state = json.loads(line)
        self.messages += self.state["sent"]
        return self.state

    def events(self) -> list[str]:
        return [m["name"] for m in self.messages if m.get("type") == "event"]

    def telemetry(self) -> dict:
        return next((m for m in reversed(self.messages) if m.get("type") == "telemetry"), {})
