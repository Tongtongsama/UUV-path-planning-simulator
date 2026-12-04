"""Exploratory M1 analysis; deliberately not the frozen S1-S3 acceptance gate."""
import json
import math
from pathlib import Path

from ros2.twin_axial_g12_real_v3 import mission as parent
from ros2.twin_axial_maze6dof import mission as maze


def _load(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _lines(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()
            if line.strip()]


def analyze_maze_run(directory):
    directory = Path(directory)
    try:
        status = _load(directory / "run_status.json")
        meta = _load(directory / "metadata.json")
        plan = _load(directory / "plan.json")
        records = _lines(directory / "transactions.jsonl")
        nav = _lines(directory / "navigation.jsonl")
        pose_path = directory / "gazebo_poses.jsonl"
        poses = _lines(pose_path) if pose_path.exists() else []
        if not records:
            raise ValueError("No transactions recorded")
        world = maze.environment_from_world((directory / "worlds/minimal.world").read_text())
        path = parent.Path(tuple(parent.Pose(x=x, z=z) for x, z in plan["path"]))
        distances = [parent.path_distance(path, parent.planning_pose(r)) for r in records]
        clearances = []
        previous = parent.initial("P0").pose
        for row in records:
            pose = parent.planning_pose(row)
            clearances.append(maze.segment_clearance(world, previous, pose))
            previous = pose
        nav_clearance = [row.get("swept_clearance_m") for row in nav if row.get("swept_clearance_m") is not None]
        min_clearance = min(clearances + nav_clearance) if nav_clearance else min(clearances)
        rms = math.sqrt(sum(value * value for value in distances) / len(distances))
        checks = {
            "completed": status.get("status") == "completed" and status.get("error") is None,
            "valid_states": all(row.get("valid") for row in records),
            "arrived": status.get("arrival_time") is not None,
            "within_300s": status.get("arrival_time") is not None and status["arrival_time"] <= 300,
            "safety_clearance": min_clearance >= 0.9 - 1e-6,
            "tracking_rms": rms <= 0.35,
            "tracking_max": max(distances) <= 0.8,
            "out_of_plane_y": max(abs(row["position_enu_m"][1]) for row in records) <= 0.05,
            "out_of_plane_attitude": (
                max(abs(row["roll_enu_rad"]) for row in records) <= math.radians(2)
                and max(abs(row["yaw_enu_rad"]) for row in records) <= math.radians(2)
            ),
            "state_envelope": (
                max(abs(row["pitch_nose_up_rad"]) for row in records) <= math.radians(75)
                and max(abs(row["solver_state_ned_frd"][key]) for row in records for key in ("u", "v", "w")) <= 1.5
                and max(abs(row["solver_state_ned_frd"]["q"]) for row in records) <= 0.8
            ),
            "no_direct_heave": all(abs(row["applied_wrench"]["Z"]) <= 1e-12 for row in records),
            "recording_consistent": len(nav) >= len(records) - 1,
        }
        return {
            "passed": all(checks.values()),
            "exploratory": True,
            "gate_bypassed": True,
            "scope": ("M1 6-DOF-plant x-z serpentine maze; gate bypassed for exploration only; "
                      "not a formal S1-S3 result and not a full 3D maze"),
            "checks": checks,
            "metrics": {
                "arrival_time_s": status.get("arrival_time"),
                "minimum_clearance_m": min_clearance,
                "safety_margin_m": min_clearance - 0.9,
                "path_rms_m": rms,
                "path_max_m": max(distances),
                "max_abs_y_m": max(abs(row["position_enu_m"][1]) for row in records),
                "max_abs_roll_deg": math.degrees(max(abs(row["roll_enu_rad"]) for row in records)),
                "max_abs_yaw_deg": math.degrees(max(abs(row["yaw_enu_rad"]) for row in records)),
                "max_abs_pitch_deg": math.degrees(max(abs(row["pitch_nose_up_rad"]) for row in records)),
                "max_speed_mps": max(max(abs(row["solver_state_ned_frd"][key]) for key in ("u", "v", "w"))
                                     for row in records),
                "steps": len(records),
            },
            "scene": plan.get("scene"),
            "case": plan.get("case"),
            "flow": plan.get("flow"),
            "model": meta.get("model"),
            "dynamics": meta.get("dynamics"),
            "gazebo_pose_samples": len(poses),
            "cleanup_error": status.get("cleanup_error"),
            "limitations": [
                "gate bypassed for exploratory M1; not part of the frozen S1-S3 matrix",
                "Gazebo pose mirror is not recorded in this run" if not poses else
                "Gazebo pose mirror is recorded",
                "MAS cleanup unavailable" if status.get("cleanup_error") else "cleanup complete",
                "longitudinal x-z maze; no yaw/sway actuator or full 3D path planning",
            ],
            "error": status.get("error"),
        }
    except Exception as exc:
        return {"passed": False, "exploratory": True, "gate_bypassed": True,
                "error": str(exc)}
