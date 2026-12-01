"""Replay a recorded loaded-lift miss through checked set-down and Reset."""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import pickle
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.payload import PayloadBox, retreat_contact_scene, split_finger_sweeps
from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.config import load_workspace_config
from openyam_coordinator_agentic.dense_scene_registration import DenseObjectSceneRegistrationModule
from openyam_coordinator_agentic.placement_preview import released_box
from openyam_coordinator_agentic.task_workflow import matrix_pose, reset_support_targets

GROUP = "manipulator"
FOOTPRINT_MARGIN_M = 0.01


def json_lines(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.startswith("{")]


def transform(position: list[float], quaternion: list[float] | None = None) -> np.ndarray:
    result = np.eye(4)
    result[:3, 3] = position
    if quaternion is not None:
        result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return result


def after(plan: Any) -> JointState:
    trajectory = plan.plan.trajectory
    return JointState(
        ts=time.time(),
        name=trajectory.joint_names,
        position=trajectory.points[-1].positions,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--attempt", required=True)
    parser.add_argument("--frame", required=True, help="Aligned RGB-D filename in the recording")
    args = parser.parse_args()
    run = args.recording
    os.environ["OPENYAM_WORKSPACE_CONFIG"] = str(run / "profile.json")
    from openyam_coordinator_agentic.blueprints.ar import (
        ARCheckedManipulationConfig,
        make_openyam_ar_grasp_agent,
    )

    profile = load_workspace_config(run / "profile.json")
    blueprint = make_openyam_ar_grasp_agent(profile).solidify()
    config = ARCheckedManipulationConfig(
        **next(
            atom.kwargs
            for atom in blueprint.active_blueprints
            if atom.module.__name__ == "ARCheckedManipulationModule"
        )
    )
    trial = run / "batch" / "attempts" / args.attempt
    command = json_lines(trial / "control.jsonl")
    result = next(row for row in command if row.get("type") == "attempt_result")
    if result["outcome"] != "failed" or "missed target" not in result["reason"]:
        raise ValueError(f"{args.attempt} does not contain a recorded arrival miss")
    source = transform(next(row["source_m"] for row in command if row.get("type") == "ready"))
    events = [
        row
        for row in json_lines(trial / "backend.jsonl")
        if datetime.fromisoformat(row["timestamp"]).timestamp() <= result["at"] / 1000
    ]
    close = next(
        i
        for i, row in enumerate(events)
        if row.get("event") == "OpenYAM close completed" and row.get("success") is True
    )
    contact = next(row for row in reversed(events[:close]) if row.get("phase") == "linear_end")
    lift = next(row for row in reversed(events[close:]) if row.get("phase") == "linear_end")
    perception = next(
        row for row in reversed(events[:close]) if row.get("event") == "OpenYAM grasp perception"
    )
    size = tuple(np.array(perception["bounds_max_m"]) - perception["bounds_min_m"])
    contact_tcp, lifted_tcp = (
        transform(row["reached_fk"]["position_m"], row["reached_fk"]["quaternion_xyzw"])
        for row in (contact, lift)
    )
    attachment = np.linalg.solve(contact_tcp, source)
    carried = lifted_tcp @ attachment
    support = profile.bench_top_z_m
    bench = next(item for item in config.obstacles if item.name == "bench")
    proxy_bottom = max(support, source[2, 3] - size[2] / 2)
    candidates = reset_support_targets(carried, size, bench, proxy_bottom, FOOTPRINT_MARGIN_M)

    camera = json.loads((run / "camera-pose.json").read_text())
    optical = transform(camera["position"], camera["orientation"])
    with np.load(run / "rgbd" / args.frame) as image:
        depth = image["depth"]
        info = SimpleNamespace(K=image["K"].ravel(), height=depth.shape[0], width=depth.shape[1])
    capture = SimpleNamespace(data=depth), SimpleNamespace(to_matrix=lambda: optical), info
    scene_check = object.__new__(DenseObjectSceneRegistrationModule)
    scene_check.config = SimpleNamespace(support_plane_z_m=support)
    clear = [
        candidate
        for candidate in candidates
        if scene_check._support_patch_clear(capture, candidate, size, FOOTPRINT_MARGIN_M)
    ]

    model, contacts = split_finger_sweeps(config.model)
    tip = next(item.tip_link for item in model.planning_groups if item.name == GROUP)
    object_id = perception["object_id"]
    payload = PayloadBox(
        object_id,
        1,
        tip,
        size,
        tuple(attachment[:3, 3]),
        tuple(Rotation.from_matrix(attachment[:3, :3]).as_euler("xyz")),
        contacts,
    )
    obstacles = [item.to_obstacle() for item in config.obstacles]
    carry_scene = pickle.dumps((obstacles, payload), protocol=5)
    carry_model = payload.model_config(model)
    home = json.loads((run / "resolved-config.json").read_text())["home_joints"]
    reset = JointState(name=list(home), position=list(home.values()))
    start = JointState(
        ts=time.time(), name=lift["joints"]["names"], position=lift["joints"]["positions"]
    )
    worker = PlanningWorker(config, advisory=True)
    try:
        for candidate in clear:
            target = matrix_pose(candidate @ np.linalg.inv(attachment), "world")
            move = worker.call(
                "plan_absolute_cartesian",
                start,
                target,
                GROUP,
                scene=carry_scene,
                planning_model=carry_model,
            )
            if not move.succeeded:
                continue
            placed = released_box(object_id, size, "world", candidate)
            full_scene = pickle.dumps(([*obstacles, placed], None), protocol=5)
            scoped_scene = retreat_contact_scene(full_scene, placed.name, contacts)
            retreat = matrix_pose(candidate @ np.linalg.inv(attachment), "world")
            retreat.position += Vector3(0, 0, profile.grasp_execution.pregrasp_offset)
            pull = worker.call(
                "plan_absolute_cartesian",
                after(move),
                retreat,
                GROUP,
                scene=scoped_scene,
                planning_model=model,
            )
            if not pull.succeeded or not worker.call(
                "check_configuration",
                after(pull),
                scene=full_scene,
                planning_model=model,
            ):
                continue
            home_plan = worker.call(
                "plan_to_joints",
                after(pull),
                {GROUP: reset},
                scene=full_scene,
                planning_model=model,
                speed_scale=0.75,
            )
            if home_plan.succeeded:
                print(
                    json.dumps(
                        {
                            "recorded_miss": result["reason"],
                            "recorded_lift_mm": float(
                                (lifted_tcp[2, 3] - contact_tcp[2, 3]) * 1000
                            ),
                            "clear_footprints": len(clear),
                            "footprints_checked": len(candidates),
                            "nearest_reachable_support_xy_m": candidate[:2, 3].tolist(),
                            "lateral_displacement_m": float(
                                np.linalg.norm(candidate[:2, 3] - carried[:2, 3])
                            ),
                            "modeled_setdown_retreat_reset_s": [
                                plan.plan.trajectory.duration for plan in (move, pull, home_plan)
                            ],
                        }
                    ),
                    flush=True,
                )
                return
    finally:
        worker.close()
    raise ValueError(f"No checked recovery route among {len(clear)} camera-clear footprints")


if __name__ == "__main__":
    main()
