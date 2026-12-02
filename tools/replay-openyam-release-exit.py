"""Replay a recorded supported release from measured arm joints without connecting to hardware."""

import argparse
import json
import os
from pathlib import Path
import pickle
import time

import numpy as np

from dimos.ar.manipulation.operation import limit_clamped_zero_target
from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.config import load_workspace_config
from openyam_coordinator_agentic.placement_preview import plan_release_exit, released_box
from openyam_coordinator_agentic.workspace_geometry import WorkspaceBoxConfig


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", required=True, type=Path)
    parser.add_argument("--backend-log", required=True, type=Path)
    parser.add_argument("--reset-speed-scale", type=float)
    parser.add_argument(
        "--obstacle-box", type=float, nargs=6, metavar=("X", "Y", "Z", "DX", "DY", "DZ"),
        help="Add an axis-aligned replay obstacle by center and dimensions in world metres.",
    )
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    os.environ["OPENYAM_WORKSPACE_CONFIG"] = str(args.profile.resolve())
    from openyam_coordinator_agentic.blueprints.ar import (
        ARCheckedManipulationConfig,
        make_openyam_ar_grasp_agent,
    )

    profile = load_workspace_config(args.profile)
    blueprint = make_openyam_ar_grasp_agent(profile).solidify()
    config = ARCheckedManipulationConfig(**next(
        atom.kwargs for atom in blueprint.active_blueprints
        if atom.module.__name__ == "ARCheckedManipulationModule"
    ))
    with args.backend_log.open() as stream:
        events = [json.loads(line) for line in stream if line.startswith("{")]
    release_index = next(i for i, row in enumerate(events)
                         if row.get("event") == "OpenYAM placement release verified")
    start = next(row for row in events[release_index:] if row.get("phase") == "linear_start")
    measured = next(row for row in reversed(events[:release_index])
                    if row.get("event") == "OpenYAM measured release pose")
    perception = next(row for row in reversed(events[:release_index])
                      if row.get("event") == "OpenYAM grasp perception")
    # Use the measured center and the observed source dimensions to reconstruct
    # a conservative axis-aligned proxy. The original proxy rotation is absent.
    size = tuple(np.asarray(perception["bounds_max_m"]) - perception["bounds_min_m"])
    object_pose = np.eye(4)
    object_pose[:3, 3] = measured["measured_m"]
    obstacle = released_box(perception["object_id"], size, "world", object_pose)
    obstacles = [item.to_obstacle() for item in config.obstacles]
    if args.obstacle_box is not None:
        center, dimensions = args.obstacle_box[:3], args.obstacle_box[3:]
        if not np.isfinite(args.obstacle_box).all() or any(size <= 0 for size in dimensions):
            parser.error("--obstacle-box requires finite coordinates and positive dimensions")
        obstacles.append(WorkspaceBoxConfig(
            name="replay-blocker", center_m=tuple(center), size_m=tuple(dimensions),
            quaternion_xyzw=(0, 0, 0, 1),
        ).to_obstacle())
    unloaded = pickle.dumps(([*obstacles, obstacle], None), protocol=5)
    feedback = JointState(
        ts=time.time(), name=start["joints"]["names"], position=start["joints"]["positions"],
    )
    group = start["planning_group"]
    tcp = start["reached_fk"]
    attained = PoseStamped(
        frame_id="world", position=tcp["position_m"], orientation=tcp["quaternion_xyzw"],
    )
    target = PoseStamped(
        frame_id=attained.frame_id, orientation=attained.orientation,
        position=attained.position + attained.orientation.rotate_vector(
            Vector3(0, 0, profile.grasp_execution.pregrasp_offset)
        ),
    )
    rest = limit_clamped_zero_target(config.model.model.load().xml, list(feedback.name))
    speed = config.default_speed_scale if args.reset_speed_scale is None else args.reset_speed_scale
    if not 0 < speed <= 1:
        parser.error("--reset-speed-scale must be greater than zero and at most one")
    worker = PlanningWorker(config, advisory=False)
    report = {
        "measured_joints_rad": feedback.position,
        "reconstructed_proxy_size_m": size,
        "recorded_release": True,
        "replay_obstacle_box_m": args.obstacle_box,
        "reset_target_rad": rest.position,
        "reset_speed_scale": speed,
    }
    try:
        report["normal_start_clear"] = bool(
            worker.call("check_configuration", feedback, scene=unloaded),
        )
        try:
            goal, withdrawal, returning = plan_release_exit(
                worker, config.model, feedback, group, obstacle, target, unloaded,
                release_pose=attained, rest=rest, return_speed_scale=speed,
            )
        except ValueError as error:
            report["modeled_release_admission"] = "blocked_before_opening"
            report["reason"] = str(error)
        else:
            assert withdrawal.plan is not None and returning is not None and returning.plan is not None
            report["modeled_release_admission"] = "checked_exit_and_reset"
            report["withdrawal_goal_m"] = goal.position.to_list()
            report["withdrawal_s"] = withdrawal.plan.trajectory.duration
            report["reset_s"] = returning.plan.trajectory.duration
    finally:
        worker.close()
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report))


if __name__ == "__main__":
    main()
