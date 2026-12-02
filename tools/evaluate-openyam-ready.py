"""Rank OpenYAM Ready candidates with recorded scenes and a hardware-free planner."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from itertools import cycle, islice, product
import json
import os
from pathlib import Path
import pickle
import time
from types import SimpleNamespace
from typing import Any

import numpy as np
import pinocchio as pin
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.payload import retreat_contact_scene, split_finger_sweeps
from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.config import OpenYamWorkspaceConfig, load_workspace_config
from openyam_coordinator_agentic.placement_preview import (
    PlacementPath,
    preview_placement_path,
    released_box,
)
from openyam_coordinator_agentic.task_workflow import matrix_pose

GROUP = "manipulator"
SPEED_SCALE = 0.75
GRID_M = 0.05
REPEATS = 3


@dataclass(frozen=True)
class Placement:
    attempt: str
    retreat: JointState
    pregrasp: np.ndarray
    grasp: np.ndarray
    source: np.ndarray
    destination: np.ndarray
    placed: Obstacle


def records(path: Path) -> list[dict[str, Any]]:
    return [json.loads(line) for line in path.read_text().splitlines() if line.startswith("{")]


def transform(position: list[float], quaternion: list[float] | None = None) -> np.ndarray:
    result = np.eye(4)
    result[:3, 3] = position
    if quaternion is not None:
        result[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    return result


def joint_state(joints: dict[str, float]) -> JointState:
    return JointState(ts=time.time(), name=list(joints), position=list(joints.values()))


def read_placement(run: Path, attempt: str) -> Placement:
    directory = run / "batch" / "attempts" / attempt
    events = records(directory / "backend.jsonl")
    control = records(directory / "control.jsonl")
    if not any(row.get("outcome") == "completed" for row in control):
        raise ValueError(f"{attempt} is not a recorded successful placement")
    clear_index = next(
        i
        for i, row in enumerate(events)
        if row.get("event") == "OpenYAM retreat clearance" and row.get("clear") is True
    )
    retreat = next(
        row["joints"] for row in reversed(events[:clear_index]) if row.get("phase") == "linear_end"
    )
    close_index = next(
        i
        for i, row in enumerate(events)
        if row.get("event") == "OpenYAM close completed" and row.get("success") is True
    )
    grasp = next(
        row for row in reversed(events[:close_index]) if row.get("event") == "OpenYAM grasp target"
    )
    perception = next(
        row
        for row in reversed(events[:close_index])
        if row.get("event") == "OpenYAM grasp perception"
    )
    pregrasp = grasp["pregrasp"]
    release = next(
        row
        for row in reversed(events[:clear_index])
        if row.get("event") == "OpenYAM measured release pose"
    )
    ready = next(row for row in control if row.get("type") == "ready")
    size = tuple(np.asarray(perception["bounds_max_m"]) - np.asarray(perception["bounds_min_m"]))
    return Placement(
        attempt,
        joint_state(dict(zip(retreat["names"], retreat["positions"], strict=True))),
        transform(pregrasp["position_m"], pregrasp["quaternion_xyzw"]),
        transform(grasp["grasp"]["position_m"], grasp["grasp"]["quaternion_xyzw"]),
        transform(ready["source_m"]),
        transform(ready["destination_m"]),
        released_box(grasp["object_id"], size, "world", transform(release["measured_m"])),
    )


class CameraClearance:
    def __init__(
        self,
        config: Any,
        profile: OpenYamWorkspaceConfig,
        lower: list[float],
        upper: list[float],
    ) -> None:
        description = config.model.model.load()
        self.model = pin.buildModelFromXML(description.xml)
        self.data = self.model.createData()
        self.geometry = pin.buildGeomFromUrdfString(
            self.model,
            description.xml,
            pin.GeometryType.COLLISION,
            None,
            [str(profile.collision_model.parent)],
        )
        self.geometry_data = pin.GeometryData(self.geometry)
        self.moving_boxes = {}
        for index, item in enumerate(self.geometry.geometryObjects):
            if item.parentJoint == 0:
                continue
            item.geometry.computeLocalAABB()
            bounds = item.geometry.aabb_local
            self.moving_boxes[index] = np.asarray(list(product(*zip(bounds.min_, bounds.max_))))
        # The view volume contains rays from the calibrated camera to the
        # complete work area, from the bench plane to the highest target.
        workspace_corners = list(
            product(
                (lower[0], upper[0]),
                (lower[1], upper[1]),
                (profile.bench_top_z_m, upper[2]),
            )
        )
        self.halfspaces = ConvexHull([profile.camera_translation_m, *workspace_corners]).equations

    def clear(self, joints: dict[str, float]) -> bool:
        pin.updateGeometryPlacements(
            self.model,
            self.data,
            self.geometry,
            self.geometry_data,
            model_positions(self.model, joints),
        )
        for index, corners in self.moving_boxes.items():
            placement = self.geometry_data.oMg[index]
            world = corners @ placement.rotation.T + placement.translation
            signed_distance = world @ self.halfspaces[:, :3].T + self.halfspaces[:, 3]
            if not np.any(np.all(signed_distance > 0.005, axis=0)):
                return False
        return True


def model_positions(model: Any, joints: dict[str, float]) -> np.ndarray:
    positions = pin.neutral(model)
    for name, value in joints.items():
        local_name = name if model.existJointName(name) else name.rsplit("/", 1)[-1]
        joint = model.joints[model.getJointId(local_name)]
        positions[joint.idx_q] = value
    return positions


def targets(
    placements: list[Placement],
    lower: list[float],
    upper: list[float],
) -> dict[tuple[float, float], tuple[PoseStamped, PoseStamped]]:
    grid = {}
    for x, y in product(
        *(np.arange(lo, hi + 1e-8, GRID_M) for lo, hi in zip(lower[:2], upper[:2]))
    ):
        xy = np.array([x, y])
        template = min(placements, key=lambda pose: np.linalg.norm(pose.source[:2, 3] - xy))
        displacement = np.r_[xy - template.source[:2, 3], 0.0]
        pregrasp = template.pregrasp.copy()
        grasp = template.grasp.copy()
        pregrasp[:3, 3] += displacement
        grasp[:3, 3] += displacement
        grid[(round(float(x), 4), round(float(y), 4))] = (
            matrix_pose(pregrasp, "world"),
            matrix_pose(grasp, "world"),
        )
    return grid


def duration(
    worker: PlanningWorker,
    start: JointState,
    action: str,
    goal: Any,
    scene: bytes,
) -> float | None:
    result = worker.call(action, start, {GROUP: goal}, scene=scene, speed_scale=SPEED_SCALE)
    return float(result.plan.trajectory.duration) if result.succeeded else None


def pickup_duration(
    worker: PlanningWorker,
    start: JointState,
    goal: tuple[PoseStamped, PoseStamped],
    scene: bytes,
) -> float | None:
    pregrasp, grasp = goal
    transit = worker.call(
        "plan_to_poses", start, {GROUP: pregrasp}, scene=scene, speed_scale=SPEED_SCALE
    )
    if not transit.succeeded:
        return None
    trajectory = transit.plan.trajectory
    entry = joint_state(
        dict(zip(trajectory.joint_names, trajectory.points[-1].positions, strict=True))
    )
    insertion = worker.call(
        "plan_absolute_cartesian", entry, grasp, GROUP, scene=scene, verify_grasp_limits=True
    )
    if not insertion.succeeded:
        return None
    return float(trajectory.duration + insertion.plan.trajectory.duration)


def pickup_timings(
    worker: PlanningWorker,
    start: JointState,
    grid: dict[tuple[float, float], Any],
    scene: bytes,
) -> dict[tuple[float, float], float]:
    timings = {}
    for xy, goal in grid.items():
        try:
            durations = [pickup_duration(worker, start, goal, scene) for _ in range(REPEATS)]
        except ValueError as error:
            print(f"Grid target {xy} unavailable: {error}", flush=True)
            continue
        values = [value for value in durations if value is not None]
        if len(values) == REPEATS:
            timings[xy] = float(np.median(values))
    return timings


def timing_summary(values: list[float]) -> dict[str, float]:
    median, p90 = np.quantile(values, [0.5, 0.9])
    return {"median_s": float(median), "p90_s": float(p90)}


def rank_recorded_pairs(
    worker: PlanningWorker, config: Any, placements: list[Placement], obstacles: list[Obstacle],
    home: JointState, candidates: list[tuple[float, list[float], dict[str, float]]],
    report: dict[str, Any], output: Path,
) -> None:
    """Compare complete return-and-next-pickup routes for consecutive recordings."""
    by_id = {int(item.attempt): item for item in placements}
    pairs = [(item, by_id[int(item.attempt) + 1]) for item in placements
             if int(item.attempt) + 1 in by_id]
    if not pairs:
        raise ValueError("Need at least one pair of consecutive successful recorded attempts")
    model, fingers = split_finger_sweeps(config.model)
    if model is not config.model or not fingers:
        raise ValueError("Recorded pickup replay requires native finger contact geometry")
    scenes = []
    for previous, following in pairs:
        released = pickle.dumps(([*obstacles, previous.placed], None), protocol=5)
        object_id = following.placed.name.removeprefix("placed:")
        source = released_box(object_id, following.placed.dimensions, "world", following.source)
        source.name = f"observed:{object_id}"
        full = pickle.dumps(([*obstacles, source], None), protocol=5)
        pickup = retreat_contact_scene(full, source.name, fingers, expected=source)
        goal = matrix_pose(following.pregrasp, "world"), matrix_pose(following.grasp, "world")
        scenes.append((previous, following, released, pickup, goal))

    def evaluate(joints: JointState) -> list[dict[str, Any]]:
        results = []
        for previous, following, released, pickup, goal in scenes:
            returned = duration(worker, previous.retreat, "plan_to_joints", joints, released)
            picked = pickup_duration(worker, joints, goal, pickup) if returned is not None else None
            to_reset = duration(worker, joints, "plan_to_joints", home, released) if picked is not None else None
            results.append({"from": previous.attempt, "to": following.attempt,
                            "return_s": returned, "pickup_s": picked, "ready_to_reset_s": to_reset,
                            "combined_s": None if returned is None or picked is None else returned + picked})
        return results

    report["evaluation"] = "consecutive recorded return plus next pickup; trajectory durations only"
    report["limitations"] = ["Released proxy is reconstructed axis aligned from logged bounds and center",
                             "No runtime latency, settling, sensing, physical validation or thermal measurement",
                             "Ready must not be activated from this offline ranking alone"]
    report["reset_pairs"] = evaluate(home)
    report["candidates"] = []
    for number, (load, components, joints) in enumerate(candidates, 1):
        routes = evaluate(joint_state(joints))
        valid = all(row["combined_s"] is not None and row["ready_to_reset_s"] is not None for row in routes)
        score = float(np.mean([row["combined_s"] for row in routes])) if valid else None
        report["candidates"].append({"joints": joints, "shoulder_elbow_nm": components,
                                     "max_predicted_joint_load_nm": load, "pairs": routes,
                                     "mean_combined_s": score, "valid": valid})
        print(f"candidate {number}/{len(candidates)} valid={valid} mean_s={score}", flush=True)
        output.write_text(json.dumps(report, indent=2) + "\n")
    eligible = [row for row in report["candidates"] if row["valid"]]
    report["candidate"] = min(eligible, key=lambda row: row["mean_combined_s"]) if eligible else None


def replay_placements(
    worker: PlanningWorker,
    config: Any,
    placements: list[Placement],
    obstacles: list[Obstacle],
    home: JointState,
    candidate: dict[str, float],
    count: int,
    *,
    observed_sources: bool = False,
) -> list[dict[str, Any]]:
    """Check independent recorded apple scenes through the complete placement path."""
    group = next(item for item in config.model.planning_groups if item.name == GROUP)
    results = []
    for iteration, recorded in enumerate(islice(cycle(placements), count), 1):
        ready = joint_state(candidate)
        start = home if iteration == 1 else ready
        start.ts = time.time()
        object_id = recorded.placed.name.removeprefix("placed:")
        pickup_obstacles = list(obstacles)
        if observed_sources:
            observed = released_box(object_id, recorded.placed.dimensions, "world", recorded.source)
            observed.name = f"observed:{object_id}"
            pickup_obstacles.append(observed)
        scene = pickle.dumps((pickup_obstacles, None), protocol=5)
        adapter = SimpleNamespace(
            feedback=start,
            config=config,
            scene_snapshot=lambda: scene,
            _get_worker=lambda **_: worker,
            list_planning_groups=lambda: [SimpleNamespace(id=GROUP, tip_frame=group.tip_link)],
        )
        attachment = np.linalg.solve(recorded.grasp, recorded.source)
        lift = recorded.grasp.copy()
        lift[2, 3] += 0.045
        place = recorded.destination @ np.linalg.inv(attachment)
        preplace = place.copy()
        preplace[:3, 3] += place[:3, 2] * 0.085
        poses = (recorded.pregrasp, recorded.grasp, lift, preplace, place)
        path = PlacementPath(
            *(matrix_pose(pose, "world") for pose in poses),
            object_id,
            recorded.placed.dimensions,
            attachment,
        )
        row: dict[str, Any] = {
            "iteration": iteration,
            "recorded_attempt": recorded.attempt,
            "initial_pose": "reset" if iteration == 1 else "ready",
            "horizontal_shift_mm": float(
                np.linalg.norm((recorded.source - recorded.destination)[:2, 3]) * 1000
            ),
        }
        try:
            checked = preview_placement_path(adapter, GROUP, [path], retain_pickup=lambda *_: None)
            placed = released_box(object_id, path.box_size, "world", recorded.destination)
            released = pickle.dumps(([*obstacles, placed], None), protocol=5)
            attained = joint_state(
                dict(
                    zip(
                        checked["joint_names"],
                        checked["trajectory"][-1]["positions"],
                        strict=True,
                    )
                )
            )
            to_ready = duration(worker, attained, "plan_to_joints", ready, released)
            to_reset = duration(worker, ready, "plan_to_joints", home, released)
            row.update(
                placement_through_retreat_motion_s=checked["duration"],
                retreat_to_ready_s=to_ready,
                ready_to_reset_s=to_reset,
                passed=to_ready is not None and to_reset is not None,
            )
        except (ValueError, RuntimeError) as error:
            row.update(passed=False, error=str(error))
        results.append(row)
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--placements", nargs="+", required=True)
    parser.add_argument(
        "--replay-count",
        type=int,
        default=0,
        help="Also replay full placement paths after selecting Ready",
    )
    parser.add_argument(
        "--observed-sources", action="store_true",
        help="Install the recorded selected object as a native collision proxy before each pickup",
    )
    parser.add_argument(
        "--recorded-pairs", action="store_true",
        help="Rank every camera-clear sample by checked return plus next recorded pickup",
    )
    parser.add_argument(
        "--grid-check", action="store_true",
        help="Compare candidate pickup reachability across the synthetic workspace grid",
    )
    args = parser.parse_args()
    if args.replay_count < 0:
        parser.error("--replay-count must be nonnegative")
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
    settings = json.loads((run / "resolved-config.json").read_text())
    home = settings["home_joints"]
    area = settings["attempts"][0]["authorization"]
    lower, upper = area["min_m"], area["max_m"]
    placements = [read_placement(run, attempt) for attempt in args.placements]
    grid = targets(placements, lower, upper)
    obstacles = [item.to_obstacle() for item in config.obstacles]
    scene = pickle.dumps((obstacles, None), protocol=5)
    released = {
        record.attempt: pickle.dumps(([*obstacles, record.placed], None), protocol=5)
        for record in placements
    }

    clearance = CameraClearance(config, profile, lower, upper)
    gravity = pin.buildModelFromUrdf(
        str(profile.collision_model.parent / "gravity-model/mass-model.urdf")
    )
    gravity_data = gravity.createData()
    home_vector = np.asarray(list(home.values()))
    observed = np.asarray(
        [
            [dict(zip(p.retreat.name, p.retreat.position, strict=True))[name] for name in home]
            for p in placements
        ]
    )
    templates = [*observed, np.median(observed, axis=0)]
    samples = []
    for template, fraction, yaw_offset in product(
        templates, np.arange(0.1, 0.9, 0.1), (-0.35, 0.0, 0.35)
    ):
        candidate = home_vector + fraction * (template - home_vector)
        candidate[0] += yaw_offset
        samples.append(candidate)
    # Poses closer to vertical can reduce the holding load while still
    # shortening the large yaw motion away from Reset.
    for yaw, pitch_fraction, elbow_fraction in product(
        np.arange(-1.6, -0.39, 0.2),
        (0.0, 0.15, 0.3, 0.45),
        (0.0, 0.15, 0.3, 0.45),
    ):
        candidate = home_vector.copy()
        candidate[0] = yaw
        candidate[1:4] += (templates[-1] - home_vector)[1:4] * [
            pitch_fraction,
            elbow_fraction,
            elbow_fraction,
        ]
        samples.append(candidate)
    candidates = []
    for candidate in samples:
        joints = dict(zip(home, candidate.tolist(), strict=True))
        if not clearance.clear(joints):
            continue
        load = pin.computeGeneralizedGravity(
            gravity, gravity_data, model_positions(gravity, joints)
        )
        shoulder_elbow = [
            float(load[gravity.joints[gravity.getJointId(f"yam_joint{n}")].idx_v]) for n in (2, 3)
        ]
        candidates.append((max(map(abs, shoulder_elbow)), shoulder_elbow, joints))

    report: dict[str, Any] = {
        "recording": str(run),
        "placements": args.placements,
        "speed_scale": SPEED_SCALE,
        "work_area_m": {"min": lower, "max": upper},
        "grid_spacing_m": GRID_M,
        "sampled_candidates": len(samples),
        "camera_clear_candidates": len(candidates),
        "pickup_plans_per_target": REPEATS,
        "candidate": None,
        "rejected": [],
    }
    reset = joint_state(home)
    worker = PlanningWorker(config, advisory=True)
    try:
        if args.recorded_pairs:
            rank_recorded_pairs(worker, config, placements, obstacles, reset, candidates, report, args.output)
            if report["candidate"] is None:
                raise ValueError("No camera-clear candidate has all checked recorded routes")
            if any(row["combined_s"] is None for row in report["reset_pairs"]):
                raise ValueError("At least one recorded Reset baseline route failed")
            if args.grid_check:
                # Grid poses are synthetic translations and do not represent
                # freshly observed object geometry or a physical bench test.
                baseline = pickup_timings(worker, reset, grid, scene)
                supported = {xy: grid[xy] for xy in baseline}
                sample = pickup_timings(worker, joint_state(report["candidate"]["joints"]), supported, scene)
                report["grid_check"] = {
                    "total": len(grid), "reset_supported": len(baseline), "ready_supported": len(sample),
                    "ready_misses": [xy for xy in baseline if xy not in sample],
                    "reset_timing": timing_summary(list(baseline.values())) if baseline else None,
                    "ready_timing": timing_summary(list(sample.values())) if sample else None,
                    "limitation": "Synthetic translated grasps and configured static obstacles only",
                }
            if args.replay_count:
                report["placement_replay"] = replay_placements(
                    worker, config, placements, obstacles, reset, report["candidate"]["joints"],
                    args.replay_count, observed_sources=args.observed_sources,
                )
            if args.grid_check and (not baseline or len(sample) != len(baseline)):
                raise ValueError("Ready did not reach every Reset-supported synthetic target")
            if any(not entry["passed"] for entry in report.get("placement_replay", ())):
                raise ValueError("At least one recorded placement replay failed")
            return
        # Keep the same Reset-reachable grid for every candidate. A miss from
        # Ready rejects the candidate instead of removing that target.
        baseline = pickup_timings(worker, reset, grid, scene)
        report["supported_targets_xy_m"] = list(baseline)
        report["unreachable_from_reset_xy_m"] = [xy for xy in grid if xy not in baseline]
        if not baseline:
            raise ValueError("Calibration found no checked Reset-to-pickup routes")
        report["baseline"] = timing_summary(list(baseline.values()))
        report["placement_to_reset_s"] = {
            p.attempt: duration(worker, p.retreat, "plan_to_joints", reset, released[p.attempt])
            for p in placements
        }
        supported_grid = {xy: grid[xy] for xy in baseline}
        for _, load, joints in sorted(candidates, key=lambda entry: entry[0]):
            ready = joint_state(joints)
            routes = {}
            for p in placements:
                routes[p.attempt] = {
                    "retreat_to_ready_s": duration(
                        worker,
                        p.retreat,
                        "plan_to_joints",
                        ready,
                        released[p.attempt],
                    ),
                    "ready_to_reset_s": duration(
                        worker,
                        ready,
                        "plan_to_joints",
                        reset,
                        released[p.attempt],
                    ),
                }
            rejection: dict[str, Any] = {"joints": joints, "placement_routes": routes}
            if all(value is not None for route in routes.values() for value in route.values()):
                sample = pickup_timings(worker, ready, supported_grid, scene)
                if len(sample) == len(baseline):
                    times = timing_summary(list(sample.values()))
                    if all(times[key] < report["baseline"][key] for key in times):
                        report["candidate"] = {
                            **rejection,
                            "predicted_shoulder_elbow_nm": load,
                            "timing": times,
                        }
                        break
                    rejection["timing"] = times
            report["rejected"].append(rejection)
        if args.replay_count and report["candidate"] is not None:
            report["placement_replay"] = replay_placements(
                worker,
                config,
                placements,
                obstacles,
                reset,
                report["candidate"]["joints"],
                args.replay_count,
                observed_sources=args.observed_sources,
            )
    finally:
        worker.close()
        args.output.write_text(json.dumps(report, indent=2) + "\n")
    if report["candidate"] is None:
        raise SystemExit("No Ready candidate met the camera, route, and timing requirements")
    if any(not entry["passed"] for entry in report.get("placement_replay", ())):
        raise SystemExit("At least one recorded placement replay failed")


if __name__ == "__main__":
    main()
