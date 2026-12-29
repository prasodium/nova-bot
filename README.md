# AI Autonomous Robot

**An ESP32-based autonomous robot car driven by a cloud vision LLM.**

The robot's *body and senses* run on two ESP32 boards, while its *brain* runs as a
Python backend that consults a vision-capable Large Language Model. The robot
continuously sees (camera), hears (microphone), orients itself (IMU), moves
(encoder motors with closed-loop PID), and speaks (streamed TTS) — and the LLM
decides what to do next.

---

## Table of Content 

1. [Check the safety behavior without hardware](#check-the-safety-behavior-without-hardware)
2. [Capabilities](#capabilities)
3. [System Overview](#system-overview)
4. [Repository Layout](#repository-layout)
5. [Quick Start](#quick-start)
6. [Configuration Reference](#configuration-reference)
7. [Safety Notes](#safety-notes)
8. [Documentation Index](#documentation-index)
9. [Roadmap](#roadmap)
10. [License](#license)

---

## Check the safety behavior without hardware

![Simulated robot stopping at a wall and turning away, then holding an emergency stop](docs/simulation.gif)

*The real firmware and backend code driving a simulated robot. The AI replies are
scripted, and the robot's size and motor response are assumed values.*

```bash
python tools/simulate.py                 # real firmware + backend logic, simulated robot (needs g++)
python tools/replay.py logs/*/*.jsonl    # replay session logs offline (Python only)
python tools/visualize.py                # rebuild the animation, docs/simulation.html
```

No ESP32, camera or OpenAI key is needed. To watch all 10 scenarios, download
[`docs/simulation.html`](docs/simulation.html) and open it in a browser. The logs
in `logs/simulated/` come from the simulator, not from the real robot. What is guarded, what is not, and how
to run the public benchmark: [`docs/SAFETY.md`](docs/SAFETY.md).

---

## Capabilities

- **Perception** — captures the scene through a XIAO ESP32-S3 Sense camera node.
- **Reasoning** — a cloud vision LLM (default: OpenAI GPT-4o-mini) interprets each frame
  together with live telemetry and the current mission.
- **Navigation** — closed-loop wheel velocity (quadrature encoders + PID) and
  heading control from the MPU6050 IMU.
- **Obstacle avoidance & recovery** — a forward SHARP IR sensor provides a fast
  on-device hard stop (default 9 cm), backed by vision-based avoidance,
  motor-stall detection, and IMU impact detection.
- **Speech output** — the backend renders TTS offline and streams PCM audio to the
  robot's MAX98357 amplifier. Playback runs in a dedicated task, so safety
  reflexes remain active while the robot talks.
- **Voice commands by name** — address the robot by its wake name (default
  `Nova`): *"Nova, go forward"*, *"Nova, stop"*. Utterances without the name are
  ignored; conversational questions are routed to the LLM.
- **Teleoperation** — a terminal client (`tools/monitor.py`) provides manual WASD
  driving and a live telemetry readout.

> **Sensor limitation.** The SHARP GP2Y0A41SK0F senses *forward only*, in the
> 4–30 cm band. It is a front bumper, not a 360° scanner. Keep speeds modest and
> do not rely on it for side or rear clearance. **It is disabled in the default
> build** (`ENABLE_SHARP 0`): fit the sensor, then set it to `1` in `config.h`.

---

## System Overview

An ESP32 cannot run a multimodal model, so the system is split into three
cooperating nodes:

```
        SENSES + BODY (on the robot)                    BRAIN (server / cloud)
   ┌───────────────────────────────────────────┐    ┌──────────────────────────────┐
   │  XIAO ESP32-S3 Sense  ──HTTP /capture───► │    │  Python backend (FastAPI)    │
   │  (camera "vision node")                   │    │   • pulls camera frames      │
   │                                           │    │   • queries a vision LLM     │
   │  ESP32 DevKit v1  ◄──WebSocket JSON──►    │◄──►│   • returns motion commands  │
   │  (main controller)                        │    │   • STT (voice in)           │
   │   • 2× N20 motors + encoders (PID)        │    │   • TTS (voice out)          │
   │   • MPU6050 IMU (heading / tilt / impact) │    │   • holds all API keys       │
   │   • SHARP IR forward distance (hard stop) │    └──────────────────────────────┘
   │   • INMP441 mic / MAX98357 + speaker     
    │
   └───────────────────────────────────────────┘
```

The controller streams telemetry up at ~10 Hz and receives structured JSON
commands back. All AI credentials and heavy computation stay on the backend —
nothing secret is stored on the ESP32s. Two loops run at two speeds: a slow
cloud *think* loop (1–3 s) and a fast on-device *control/reflex* loop (50 Hz)
that never waits on the network.

See [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) for the full design and
[`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the wire protocol.

---

## Repository Layout

```
ai-robot/
├── README.md                  Project overview (this file)
├── CHANGELOG.md               Release notes and bug-fix history
├── LICENSE                    MIT license
├── docs/
│   ├── SAFETY.md              Guarded hazards, scope, limits, verification
│   ├── ARCHITECTURE.md        System design and control loops
│   ├── HARDWARE.md            Bill of materials and power notes
│   ├── WIRING.md              Complete pin map for both boards
│   ├── PROTOCOL.md            WebSocket JSON message schema
│   ├── SETUP.md               Step-by-step bring-up guide
│   └── FLASHING.md            Building and flashing the firmware
├── firmware/
│   ├── main_controller/       ESP32 DevKit v1 — motors, encoders, IMU, audio
│   └── vision_node/           XIAO ESP32-S3 Sense — camera HTTP server
├── backend/                   Python "brain" — FastAPI + LLM + STT/TTS
├── eval/adapter.py            Adapter for the eval-mobility benchmark
├── logs/                      Session logs for offline replay
├── sim/                       Host build of the firmware + simple robot model
├── tests/                     Automated safety tests
├── tools/
│   ├── monitor.py             Teleop and telemetry CLI
│   ├── simulate.py            Closed-loop safety scenarios
│   ├── visualize.py           Animated view of those scenarios
│   └── replay.py              Offline replay of session logs
├── examples/                  Sample messages for offline testing
└── .github/workflows/         CI: firmware builds and safety tests
```

---

## Quick Start

1. **Obtain flashable binaries.** Push the repository to GitHub; the included
   Actions workflow builds both boards and publishes merged `.bin` files that
   flash at offset `0x0`. Alternatively build locally with PlatformIO. Full
   instructions: [`docs/FLASHING.md`](docs/FLASHING.md).
2. **Flash the vision node** (XIAO ESP32-S3 Sense). It joins Wi-Fi and serves
   JPEG frames at `http://<vision-ip>/capture`.
3. **Flash the main controller** (ESP32 DevKit v1). It joins Wi-Fi and opens a
   WebSocket to the backend.
4. **Run the backend:**

   ```bash
   cd backend
   python -m venv .venv && source .venv/bin/activate
   pip install -r requirements.txt
   cp .env.example .env        # then edit with your API key and node IPs
   python server.py
   ```

5. **Observe or drive manually:**

   ```bash
   python tools/monitor.py
   ```

Detailed bring-up, tuning, and troubleshooting: [`docs/SETUP.md`](docs/SETUP.md).

---

## Configuration Reference

| Setting | Location | Notes |
|---------|----------|-------|
| Wi-Fi SSID / password | `firmware/*/include/config.h` | Both boards; can be injected from CI secrets |
| Backend host / port | `firmware/main_controller/include/config.h` | WebSocket target |
| Vision node URL | `backend/.env` (`VISION_NODE_URL`) | Backend pulls frames from here |
| AI model / API key | `backend/.env` | Default model: `gpt-4o-mini` |
| Motor / encoder / I2S pins | `firmware/main_controller/include/config.h` | Verify against `docs/WIRING.md` |
| Motor driver type | `firmware/main_controller/include/config.h` | TB6612FNG (default), DRV8833, L298N |
| PID gains, speed caps, safety thresholds | `firmware/main_controller/include/config.h` | Tune on the bench, wheels raised |
| Robot name, mission, autonomy | `backend/.env` | `ROBOT_NAME`, `ROBOT_GOAL`, `AUTONOMOUS_ON_START` |
| IR hard-stop on/off | `firmware/main_controller/include/config.h` | `ENABLE_SHARP`, `0` until the sensor is fitted |
| Forward driving without the IR sensor | `backend/.env` | `REQUIRE_DISTANCE_SENSOR=true` refuses it |
| Session recording | `backend/.env` | `RECORD_SESSION=true`, see [`logs/README.md`](logs/README.md) |

---

## Safety Notes

This is a moving machine with safety-relevant behavior. Please observe the
following:

- **First power-up with wheels off the ground.** Verify motor direction, encoder
  polarity, and the steering sign convention before letting it drive.
- **Keep a physical e-stop (power cut) within reach** during early testing.
- The firmware enforces local reflexes that work without the cloud: IR
  hard-stop (once `ENABLE_SHARP` is `1`), tilt cutoff, stall/impact back-off, and a command watchdog that
  stops the motors if the link drops. Audio playback never blocks these loops.
- **Emergency stop in software:** `X` in `tools/monitor.py` (or `POST /estop`)
  refuses all motion until `R` (`POST /estop/reset`). It does not replace the
  power cut.
- The control API has no authentication. Run the robot on a trusted network.
- Do not power the motors from the ESP32's 5 V/3V3 pins — see
  [`docs/HARDWARE.md`](docs/HARDWARE.md).

---

## Documentation Index

| Document | Contents |
|----------|----------|
| [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | Node responsibilities, control loops, failure handling |
| [`docs/SAFETY.md`](docs/SAFETY.md) | Guarded hazards, scope, known limits, how to verify |
| [`docs/HARDWARE.md`](docs/HARDWARE.md) | Bill of materials, motor-driver options, power design |
| [`docs/WIRING.md`](docs/WIRING.md) | Pin-by-pin wiring tables for both boards |
| [`docs/PROTOCOL.md`](docs/PROTOCOL.md) | Complete WebSocket message reference |
| [`docs/SETUP.md`](docs/SETUP.md) | Bring-up, tuning, troubleshooting |
| [`docs/FLASHING.md`](docs/FLASHING.md) | CI builds and browser-based flashing |
| [`backend/README.md`](backend/README.md) | Backend service and HTTP control API |
| [`quadruped/README.md`](quadruped/README.md) | Separate project: 12-servo walking robot on an Arduino UNO Q |
| [`CHANGELOG.md`](CHANGELOG.md) | Version history and fixes |

---

## Roadmap

- Wider obstacle coverage (VL53L0X time-of-flight or ultrasonic array).
- On-device wake-word detection so the cloud is only queried when addressed.
- SLAM-lite mapping from camera + encoder odometry.
- Battery monitoring and return-to-base behavior.

Contributions are welcome — please open an issue or pull request.

## License

Released under the MIT License. See [`LICENSE`](LICENSE).
