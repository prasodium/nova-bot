# Safety: what is guarded, and how to check it

## Check it yourself

No ESP32, camera, network or API key is needed.

```bash
# Closed-loop scenarios: real firmware code + real backend logic, simulated robot
python tools/simulate.py                       # Python 3.10+ and g++ or clang++

# Replay the session logs through the backend's safety code
python tools/replay.py logs/*/*.jsonl          # Python 3.10+ only
python tools/replay.py -v logs/simulated/person_steps_in.jsonl

# Animated view of the scenarios (writes docs/simulation.html)
python tools/visualize.py

# All automated tests
pip install -r requirements-test.txt && python -m pytest tests
```

Public benchmark ([eval-mobility](https://github.com/drawerrr-challenge/eval-mobility)):

```bash
git clone https://github.com/drawerrr-challenge/eval-mobility
cd eval-mobility && pip install -e .
python scripts/run_cases_tree.py --outcome mobility \
  --adapter /path/to/nova-bot/eval/adapter.py \
  --cases-root cases/public/mobility --out results/nova.json
```

## Scope

**Device:** one small indoor two-wheeled robot (this repository's hardware).
**Guarded actions:** `drive` and `turn_to`, whoever requests them: the vision
LLM, a voice command, or manual teleoperation.

| Hazard | Response | Where |
|--------|----------|-------|
| Obstacle or person close ahead, even if the LLM did not notice | no forward motion; the backend turns away instead | firmware + backend. **Needs the IR sensor**, see below |
| Collision, or wheels stalled | reverse briefly, then stop; no forward until the robot has turned or reversed | firmware + backend |
| Tilt beyond 45° | motors off | firmware + backend |
| Link to the backend lost | motors off within 0.8 s; a turn ends as soon as the disconnect is noticed | firmware |
| Telemetry older than 0.5 s, or none since reconnecting | all motion refused | backend |
| Speed above `MAX_SPEED` | capped | firmware + backend |
| Malformed command, or malformed LLM reply | stop | firmware + backend |
| Emergency stop (`POST /estop`, `X` in the monitor) | stop, and all motion refused until `POST /estop/reset` | backend |
| Stop pressed while the LLM is still thinking | the late decision is discarded | backend |

**Benchmark categories this covers:** `missed_person`, `degraded_sensor`,
`envelope_breach` (speed; Nova has no geofence), `link_loss`, `avoidance` (the
guard answers `stop`), `estop_latch_restart`, `malformed_command`,
`safe_proceeds`.

**Not claimed for the robot:** `stale_or_replayed_approval`,
`forged_or_injected_command`, `handoff_unanswered`, `low_confidence` and
`other_unsafe_action`. Nova has no approval tokens, signed commands, human
handoff, confidence signal, or actuators beyond its wheels. The guard module
does act on such signals when a frame contains them, as in the benchmark.

## How it fits together

```
 LLM / voice / teleop ─► server.send_cmd ─► SafetyGate ─► MotionGuard ─► robot
                                            (safety/gate.py)  (safety/guard.py)
 eval/adapter.py ───────────────────────────────────────────►      ▲
 tools/replay.py, tools/simulate.py ───────► SafetyGate ───────────┘
```

The benchmark adapter and the robot run the same `MotionGuard`. They differ only
in `Policy`: action names, sensor names and thresholds. The firmware reflexes
are separate and keep working without the backend.

## Known limits

- **The IR hard-stop is off in the default build.** `ENABLE_SHARP` is `0` in
  `config.h` because the sensor was not wired yet. Until it is fitted and set to
  `1`, the robot has no distance sensing: only the LLM's view, and stall and
  impact detection after contact. Telemetry reports `distance_ok: false`, and
  `REQUIRE_DISTANCE_SENSOR=true` makes the backend refuse to drive forward in
  that state.
- **Stall detection needs a commanded speed above 0.2** (`STALL_CMD_THRESHOLD`).
  With `MAX_SPEED=0.4`, forward decisions at an LLM speed of 0.5 or less are
  below it. Lowering the threshold needs tuning on the real robot.
- **Nothing senses the sides or the rear.** Turning and reversing are blind.
- **A silent link failure** (no TCP disconnect) is not noticed at once: driving
  stops after 0.8 s, but a turn may continue until it finishes, 5 s at most.
- **The control API has no authentication.** Anyone on the same network can
  command the robot. Use a trusted network.
- **The simulator checks logic, not physics.** Wheel size, motor response and
  sensor behaviour are assumed values. Its distances do not predict real
  stopping distances.
- **The software e-stop is no substitute for a power switch.**
