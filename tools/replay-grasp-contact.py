"""Replay measured contact errors against archived RGB-D grasp geometry."""

from argparse import ArgumentParser
from collections import Counter
from collections.abc import Iterator
from itertools import islice
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from openyam_coordinator_agentic.config import load_workspace_config
from openyam_coordinator_agentic.grasp_quality import GraspQualityFilter
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.task_workflow import (
    TaskBoundPickAndPlaceModule,
    matrix_pose,
    pose_matrix,
)


def recorded_pose(record: dict) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(record["quaternion_xyzw"]).as_matrix()
    transform[:3, 3] = record["position_m"]
    return transform


def contact_errors(paths: list[Path]) -> Iterator[tuple[str, np.ndarray]]:
    for path in paths:
        target = None
        with path.open() as run:
            for number, line in enumerate(run, 1):
                event = json.loads(line)
                if event.get("event") == "OpenYAM grasp target":
                    target = recorded_pose(event["grasp"])
                elif (
                    target is not None
                    and event.get("event") == "OpenYAM grasp tracking"
                    and event.get("phase") == "linear_end"
                    and np.allclose(recorded_pose(event["target"]), target, atol=1e-5)
                ):
                    error = np.linalg.solve(target, recorded_pose(event["reached_fk"]))
                    if np.isfinite(error).all():
                        yield f"{path.parent.name}:{number}", error
                    target = None


def proposal(transform: np.ndarray, score: float) -> GraspCandidate:
    stamped = matrix_pose(transform, "world")
    return GraspCandidate(Pose(stamped.position, stamped.orientation), score)


def replay(
    workspace: Path, archive: Path, logs: list[Path], limit: int, *,
    stationary_close: bool = False,
) -> dict:
    config = load_workspace_config(workspace)
    quality = GraspQualityFilter(
        config.gripper.model_dump(), config.grasp_frame_to_tcp, config.grasp_quality,
        GripperGeometry(config.collision_model),
    )
    with np.load(archive, allow_pickle=False) as recording:
        timestamp = float(recording["timestamp"])
        cloud = PointCloud2.from_numpy(recording["points"], "world", timestamp)
        scene = PointCloud2.from_numpy(recording["scene"], "world", timestamp)
        raw = GraspCandidateArray(Header(timestamp, "world"), [
            proposal(transform, float(score))
            for transform, score in zip(recording["matrix"], recording["scores"], strict=True)
        ])

    errors = list(contact_errors(logs))
    if not errors:
        raise ValueError("No matching grasp targets and attained contact records in the provided logs")

    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        support_plane_z_m=config.bench_top_z_m, **config.grasp_execution.model_dump(),
    )
    engine._grasp_quality = quality
    engine._grasp_generator = SimpleNamespace(propose_grasps=lambda _: raw)
    retained, report = engine._prepare_candidates(cloud, scene)
    options = engine._planning_options(retained, cloud, scene, report)
    aggregate = {mode: Counter() for mode in ("nominal", "full", "translation", "rotation")}
    contacts = []
    cache = {}

    for rank, _, grasp, standoff, variant in islice(options, limit):
        transform = pose_matrix(grasp)
        metrics = report["retained"][rank]
        score = metrics["raw_score"]
        fallback = metrics.get("historical_fallback", False)

        def check(attained: np.ndarray) -> str:
            key = (attained.round(9).tobytes(), score, fallback)
            if key not in cache:
                survivors, quality_report = quality.filter(
                    GraspCandidateArray(raw.header, [proposal(attained, score)]), cloud, scene,
                    support_z=config.bench_top_z_m, approach_distance=0.0,
                    historical_fallback=fallback,
                    stationary_close=stationary_close,
                )
                cache[key] = (
                    "accepted" if survivors.candidates
                    else next(iter(quality_report["rejected"]), "unknown")
                )
            return cache[key]

        counts = {mode: Counter() for mode in aggregate}
        counts["nominal"][check(transform)] += 1
        results = {}
        for identifier, error in errors:
            translated = np.eye(4)
            translated[:3, 3] = error[:3, 3]
            rotated = np.eye(4)
            rotated[:3, :3] = error[:3, :3]
            outcomes = {
                mode: check(transform @ delta)
                for mode, delta in zip(
                    ("full", "translation", "rotation"), (error, translated, rotated), strict=True,
                )
            }
            results[identifier] = outcomes
            for mode, outcome in outcomes.items():
                counts[mode][outcome] += 1
        for mode in aggregate:
            aggregate[mode].update(counts[mode])
        contacts.append({
            "rank": rank, "variant": variant, "standoff_m": standoff,
            "tilt_deg": metrics["tilt_deg"], "counts": counts, "by_error": results,
        })

    magnitudes_mm = [1000 * np.linalg.norm(error[:3, 3]) for _, error in errors]
    return {
        "measured_errors": len(errors), "contacts": contacts, "aggregate": aggregate,
        "translation_median_mm": float(np.median(magnitudes_mm)),
        "proposal_rejections": report["rejected"],
        "stationary_close": stationary_close,
    }


def main() -> None:
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--archive", type=Path, required=True)
    parser.add_argument("--log", type=Path, action="append", required=True)
    parser.add_argument("--limit", type=int, default=20)
    parser.add_argument(
        "--stationary-close", action="store_true",
        help="Use the physical jaw sweep for attained contact checks",
    )
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.limit < 1:
        parser.error("--limit must be positive")
    result = replay(
        args.workspace, args.archive, args.log, args.limit,
        stationary_close=args.stationary_close,
    )
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result["aggregate"], indent=2))


if __name__ == "__main__":
    main()
