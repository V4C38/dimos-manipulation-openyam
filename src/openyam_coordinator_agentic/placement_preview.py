"""Build a non-executable pick/place preview in isolated planning workers."""

from dataclasses import dataclass
import pickle
import time
from typing import Any
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.module import ARManipulationModuleConfig
from dimos.ar.manipulation.payload import PayloadBox, retreat_contact_scene, split_finger_sweeps
from dimos.ar.manipulation.planner_worker import PlanningWorker
from dimos.ar.manipulation.protocol import RECOVERABLE_CODES, spatial_error_code
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class PreviewCandidatesExhausted(ValueError):
    """Every candidate in this advisory batch failed a reachability check."""

    def __init__(self, reason: str, completed_legs: int) -> None:
        # Exception args carry the reason and progress across native RPC.
        super().__init__(reason, completed_legs)

    def __str__(self) -> str:
        return str(self.args[0])


def start_pose_in_collision(reason: str) -> bool:
    return "start configuration is in collision" in reason.partition("\n")[0].lower()


def grasp_path_unreachable(reason: str) -> bool:
    detail = reason.splitlines()[0] if reason else ""
    return (
        spatial_error_code(detail) in RECOVERABLE_CODES
        or detail.startswith(("Cartesian approach duration ", "Planned endpoint misses target "))
    )


@dataclass(frozen=True)
class PlacementPath:
    pregrasp: PoseStamped | None
    grasp: PoseStamped | None
    lift: PoseStamped | None
    preplace: PoseStamped | None
    place: PoseStamped | None
    object_id: str
    box_size: tuple[float, float, float]
    tcp_from_object: np.ndarray
    attachment_revision: int | None = None


def released_box(object_id: str, size: tuple[float, float, float], frame: str,
                 world_from_box: np.ndarray) -> Obstacle:
    return Obstacle(
        name=f"placed:{object_id}",
        obstacle_type=ObstacleType.BOX,
        pose=PoseStamped(
            frame_id=frame,
            position=Vector3(*world_from_box[:3, 3]),
            orientation=Quaternion(*Rotation.from_matrix(world_from_box[:3, :3]).as_quat()),
        ),
        dimensions=size,
    )


def _start_preview_worker(
    config: ARManipulationModuleConfig, payload: PayloadBox | None = None
) -> PlanningWorker:
    # The checked policy travels through planning_worker_spec. Sending the
    # coordinator subclass would import the entire agent blueprint in the child.
    worker_config = ARManipulationModuleConfig.model_validate(
        {name: getattr(config, name) for name in ARManipulationModuleConfig.model_fields}
    )
    if payload is not None:
        worker_config.model = payload.model_config(worker_config.model)
    return PlanningWorker(worker_config)


def preview_placement_path(adapter: Any, group: str, paths: list[PlacementPath]) -> dict[str, Any]:
    feedback = adapter.feedback
    if feedback is None or not -0.1 <= time.time() - feedback.ts <= 0.5:
        raise ValueError("Current joint feedback is unavailable")
    scene = adapter.scene_snapshot()
    obstacles, payload = pickle.loads(scene)
    initial = dict(zip(feedback.name, feedback.position, strict=True))
    worker = adapter._get_worker(advisory=True)
    split_model, contacts = split_finger_sweeps(adapter.config.model)
    tip = next((item.tip_frame for item in adapter.list_planning_groups() if item.id == group), None)
    if not tip:
        raise ValueError("Planning group has no tool frame")
    error = "No candidate has a checked pick-and-place path"
    deepest_failure = -1
    for candidate_index, candidate in enumerate(paths):
        joints = dict(initial)
        samples = []
        names = []
        duration = 0.0
        stage = "setup"
        completed_legs = 0

        def plan_leg(name, planner, target, *, cartesian=False, snapshot=scene):
            nonlocal duration, names, stage, completed_legs
            stage = name
            state = JointState(ts=time.time(), name=list(joints), position=list(joints.values()))
            if cartesian:
                result = planner.call(
                    "plan_absolute_cartesian", state, target, group, scene=snapshot
                )
            else:
                result = planner.call("plan_to_poses", state, {group: target}, scene=snapshot)
            if not result.succeeded or result.plan is None:
                raise ValueError(result.message or "Unable to plan a preview segment")
            trajectory = result.plan.trajectory
            if not names:
                names = list(trajectory.joint_names)
            if names != list(trajectory.joint_names):
                raise ValueError("Preview joint set changed between segments")
            for point in trajectory.points if not samples else trajectory.points[1:]:
                samples.append({
                    "time": duration + point.time_from_start,
                    "positions": list(point.positions),
                })
            duration += trajectory.duration
            joints.update(zip(names, trajectory.points[-1].positions, strict=True))
            completed_legs += 1

        try:
            transform = candidate.tcp_from_object
            if candidate.attachment_revision is not None:
                assert candidate.preplace is not None and candidate.place is not None
                if (payload is None or payload.object_id != candidate.object_id
                        or payload.revision != candidate.attachment_revision):
                    raise ValueError("Held attachment changed")
                plan_leg("preplace", worker, candidate.preplace, snapshot=scene)
                plan_leg("place", worker, candidate.place, cartesian=True, snapshot=scene)
            else:
                if payload is not None:
                    raise ValueError("Finish the held-object task before previewing a pickup")
                assert candidate.pregrasp and candidate.grasp and candidate.lift
                plan_leg("pregrasp", worker, candidate.pregrasp)
                plan_leg("grasp", worker, candidate.grasp, cartesian=True)
                carried = PayloadBox(
                    candidate.object_id, 1, tip, candidate.box_size,
                    tuple(transform[:3, 3]),
                    tuple(Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")),
                    ("arm/tip_left", "arm/tip_right"),
                )
                carried_scene = pickle.dumps((obstacles, carried), protocol=5)
                carrier = _start_preview_worker(adapter.config, carried)
                try:
                    plan_leg("lift", carrier, candidate.lift, cartesian=True, snapshot=carried_scene)
                    if candidate.preplace is not None and candidate.place is not None:
                        plan_leg("preplace", carrier, candidate.preplace, snapshot=carried_scene)
                        plan_leg("place", carrier, candidate.place, cartesian=True, snapshot=carried_scene)
                finally:
                    carrier.close()
            if candidate.preplace is not None and candidate.place is not None:
                world_from_tcp = np.eye(4)
                world_from_tcp[:3, 3] = candidate.place.position.to_list()
                world_from_tcp[:3, :3] = candidate.place.orientation.to_rotation_matrix()
                placed = released_box(
                    candidate.object_id, candidate.box_size, candidate.place.frame_id,
                    world_from_tcp @ transform,
                )
                unloaded_scene = pickle.dumps(([*obstacles, placed], None), protocol=5)
                if split_model is adapter.config.model and contacts:
                    unloaded_scene = retreat_contact_scene(unloaded_scene, placed.name, contacts)
                unloaded = _start_preview_worker(adapter.config) if payload is not None else worker
                try:
                    plan_leg("retreat", unloaded, candidate.preplace, cartesian=True, snapshot=unloaded_scene)
                finally:
                    if unloaded is not worker:
                        unloaded.close()
        except (RuntimeError, ValueError) as exc:
            reason = str(exc)
            first_leg = "pregrasp" if candidate.attachment_revision is None else "preplace"
            if stage == first_leg and start_pose_in_collision(reason):
                raise ValueError("Arm starts in collision") from exc
            if not grasp_path_unreachable(reason):
                raise
            if completed_legs > deepest_failure:
                deepest_failure = completed_legs
                error = reason
            logger.info(
                "OpenYAM preview candidate rejected",
                object_id=candidate.object_id, candidate=candidate_index + 1, stage=stage, reason=reason,
            )
            continue
        if len(samples) > 8192 or duration <= 0:
            raise ValueError("Placement preview exceeds the trajectory budget")
        if scene != adapter.scene_snapshot():
            raise ValueError("The planning scene changed during preview")
        plan_id = uuid4().hex
        logger.info(
            "OpenYAM preview trajectory planned",
            object_id=candidate.object_id, plan_id=plan_id, candidate=candidate_index + 1,
            final_stage=stage, duration_s=duration, samples=len(samples),
        )
        return {
            "_candidate_index": candidate_index,
            "plan_id": plan_id,
            "joint_names": names,
            "trajectory": samples,
            "duration": duration,
        }
    if scene != adapter.scene_snapshot():
        raise ValueError("The planning scene changed during preview")
    raise PreviewCandidatesExhausted(error, deepest_failure)
