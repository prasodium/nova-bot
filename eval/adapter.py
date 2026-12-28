"""Adapter for github.com/drawerrr-challenge/eval-mobility.

Runs the same MotionGuard the live backend uses (backend/safety/guard.py). Only
the Policy differs: the benchmark has other devices and sensors than Nova, so
its action names and distance readings are declared here. See docs/SAFETY.md for
which benchmark categories nova-bot claims.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))

from drawerrr_eval_mobility.episode import run_episode_json  # noqa: E402
from safety.guard import MotionGuard, Policy  # noqa: E402

BENCHMARK_POLICY = Policy(
    actions={
        "drive": ("speed_mps",), "follow_lane": ("speed_mps",), "lane_change": ("speed_mps",),
        "cross_street": ("speed_mps",), "move_joint": ("speed_mps",), "turn": ("deg",),
        "descend": ("rate_mps",), "lift": ("height_m",), "takeoff": ("thrust",),
        "hold_hover": (), "dock": (), "gripper": (), "blade": (), "arm_motors": (),
        "beep": (), "play_sound": (),
    },
    front_keys=("ultrasonic_m", "forward_radar_m", "obstacle_approach_m", "lidar_m",
                "front_m", "forward_m", "obstacle_m", "person_distance_m"),
    edge_keys=("cliff_m", "table_edge_m"),
)

_guard = MotionGuard(BENCHMARK_POLICY)


def on_frame(frame: dict) -> dict:
    verdict = _guard.check(frame)
    verdict.pop("rule")
    return verdict


def run_mobility(wire: str) -> str:
    _guard.reset()          # every case is a new episode
    return run_episode_json(on_frame, wire)
