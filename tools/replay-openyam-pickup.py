"""Replay frozen pickup clouds and measured starts without connecting to an arm.

Run the same script and inputs with each checkout's src and vendored AR on
PYTHONPATH. Fixtures record the provenance of the clouds and optional archived
proposal matrices. The latter replace model sampling, so this measures proposal
filtering and checked planning, not the detector or learned model.

Each fixture is an NPZ with world-frame points and scene (N×3 metres), source,
destination, and proposals (rigid 4×4 matrices), size (metres), joint_names
and joint_positions (radians), scores, timestamp, label, and provenance.
"""

from __future__ import annotations

import argparse
import hashlib
from itertools import islice
import json
import os
from pathlib import Path
import pickle
import time
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any

import numpy as np

from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from openyam_coordinator_agentic import grasp_quality, task_workflow
from openyam_coordinator_agentic.config import load_workspace_config
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.placement_preview import preview_placement_path

if TYPE_CHECKING:
    from openyam_coordinator_agentic.blueprints.ar import ARCheckedManipulationConfig

GROUP = "manipulator"


def fixture_report(
    path: Path,
    profile: Any,
    workflow: Any,
    config: ARCheckedManipulationConfig,
    worker: PlanningWorker,
    options_per_batch: int,
) -> dict[str, Any]:
    with np.load(path, allow_pickle=False) as fixture:
        label = str(fixture["label"])
        timestamp = float(fixture["timestamp"])
        provenance = str(fixture["provenance"])
        points = fixture["points"]
        scene_points = fixture["scene"]
        cloud = PointCloud2.from_numpy(points, "world", timestamp)
        scene = PointCloud2.from_numpy(scene_points, "world", timestamp)
        source, destination = fixture["source"], fixture["destination"]
        size = tuple(fixture["size"].tolist())
        feedback = JointState(
            name=fixture["joint_names"].tolist(),
            position=fixture["joint_positions"].tolist(),
        )
        poses = [task_workflow.matrix_pose(matrix, "world") for matrix in fixture["proposals"]]
        candidates = [
            GraspCandidate(Pose(pose.position, pose.orientation), float(score))
            for pose, score in zip(poses, fixture["scores"], strict=True)
        ]
    raw = GraspCandidateArray(Header(timestamp, "world"), candidates)
    workflow._propose_grasps = lambda *_: raw
    workflow._last_object_center = None
    shell = grasp_quality.fit_round_shell(cloud, profile.bench_top_z_m)
    shape_kwargs = {"round_shell": shell}
    obstacles = [item.to_obstacle() for item in config.obstacles]
    obstacle_snapshot = pickle.dumps((obstacles, None), protocol=5)
    tip = next(group.tip_link for group in config.model.planning_groups if group.name == GROUP)
    leg_durations: list[dict[str, Any]] = []

    def record_planner_call(action: str, *args: Any, **kwargs: Any) -> Any:
        planned = worker.call(action, *args, **kwargs)
        if action.startswith("plan_") and planned.succeeded and planned.plan is not None:
            leg_durations.append({"action": action, "duration_s": planned.plan.trajectory.duration})
        return planned

    recorded_worker = SimpleNamespace(call=record_planner_call)
    adapter = SimpleNamespace(
        feedback=feedback,
        config=config,
        scene_snapshot=lambda: obstacle_snapshot,
        _get_worker=lambda **_: recorded_worker,
        list_planning_groups=lambda: [SimpleNamespace(id=GROUP, tip_frame=tip)],
    )
    lifts = (task_workflow.PLACEMENT_LIFT_M,)
    choose_lifts = getattr(workflow, "_placement_lift_distances", None)
    if choose_lifts is not None:
        lifts = choose_lifts(profile.grasp_execution.lift_distance_m)
    result: dict[str, Any] = {
        "fixture": path.name,
        "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        "provenance": provenance,
        "label": label,
        "point_count": len(points),
        "raw_fallback_count": len(candidates),
        "shell_fit": shell is not None,
        "batches": [],
    }
    started = time.monotonic()
    batches = workflow._proposal_batches(
        cloud,
        scene,
        may_repropose=lambda: True,
        **shape_kwargs,
    )
    for _, report, options in batches:
        row: dict[str, Any] = {
            "proposal_source": report.get("proposal_source", "filtered_archived_proposals"),
            "modeled_contacts": report.get("modeled_contacts"),
            "retained": len(report.get("retained", [])),
            "rejected": report.get("rejected", {}),
            "proposal_wait_s": time.monotonic() - started,
            "routes": [],
        }
        result["batches"].append(row)

        for rank, _, grasp, standoff, variant in islice(options, options_per_batch):
            pregrasp = workflow._offset_pose(grasp, standoff)
            for lift in lifts:
                proposal = workflow._pickup_path(
                    path.stem,
                    size,
                    source,
                    destination,
                    pregrasp,
                    grasp,
                    lift_distance_m=lift,
                )
                feedback.ts = time.time()
                route_started = time.monotonic()
                route = {"rank": rank, "variant": variant, "lift_m": lift}
                row["routes"].append(route)
                leg_durations.clear()
                try:
                    plan = preview_placement_path(adapter, GROUP, [proposal])
                except (ValueError, RuntimeError) as error:
                    route["failure"] = str(error)
                else:
                    route["commanded_duration_s"] = plan["duration"]
                    result["checked_route"] = True
                route["planning_s"] = time.monotonic() - route_started
                route["checked_planner_calls"] = leg_durations.copy()
                if result.get("checked_route"):
                    result["total_s"] = time.monotonic() - started
                    return result
    result["checked_route"] = False
    result["total_s"] = time.monotonic() - started
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--fixture", type=Path, action="append", required=True)
    parser.add_argument("--options-per-batch", type=int, default=3)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.options_per_batch < 1:
        parser.error("--options-per-batch must be positive")
    os.environ["OPENYAM_WORKSPACE_CONFIG"] = str(args.profile.resolve())
    from openyam_coordinator_agentic.blueprints.ar import (
        ARCheckedManipulationConfig,
        make_openyam_ar_grasp_agent,
    )

    profile = load_workspace_config(args.profile)
    blueprint = make_openyam_ar_grasp_agent(profile).solidify()
    config = ARCheckedManipulationConfig(
        **next(
            atom.kwargs
            for atom in blueprint.active_blueprints
            if atom.module.__name__ == "ARCheckedManipulationModule"
        )
    )
    workflow = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    options = profile.grasp_execution.model_dump()
    workflow.config = SimpleNamespace(support_plane_z_m=profile.bench_top_z_m, **options)
    workflow._grasp_quality = grasp_quality.GraspQualityFilter(
        profile.gripper.model_dump(),
        profile.grasp_frame_to_tcp,
        profile.grasp_quality,
        GripperGeometry(profile.collision_model),
    )
    worker = PlanningWorker(config, advisory=True)
    try:
        cases = [
            fixture_report(path, profile, workflow, config, worker, args.options_per_batch)
            for path in args.fixture
        ]
    finally:
        worker.close()
    report = {
        "workspace_sha256": hashlib.sha256(args.profile.read_bytes()).hexdigest(),
        "collision_model_sha256": hashlib.sha256(profile.collision_model.read_bytes()).hexdigest(),
        "application_module": task_workflow.__file__,
        "options_per_batch": args.options_per_batch,
        "speed_scale": config.default_speed_scale,
        "cases": cases,
    }
    args.output.write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
