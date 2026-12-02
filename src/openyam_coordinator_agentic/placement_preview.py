"""Build a non-executable pick/place preview in isolated planning workers."""

from collections import OrderedDict
from collections.abc import Callable
from dataclasses import dataclass, replace
import hashlib
import pickle
import time
from typing import Any
from uuid import uuid4

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.ar.manipulation.model_config import soft_joint_limits
from dimos.ar.manipulation.payload import (
    PayloadBox,
    retreat_contact_scene,
    split_finger_sweeps,
)
from dimos.ar.manipulation.protocol import RECOVERABLE_CODES, spatial_error_code
from dimos.manipulation.manipulation_spec import PlanResult
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.grasp_quality import pose_matrix

logger = setup_logger()

PickupPreviewCache = OrderedDict[tuple[object, ...], PlanResult]


class PreviewPregraspDeferred(ValueError):
    """A short seed search missed; this pregrasp needs the configured budget."""


class PreviewCandidatesExhausted(ValueError):
    """Every candidate in this advisory batch failed a reachability check."""

    def __init__(self, reason: str, completed_legs: int) -> None:
        # Exception args carry the reason and progress across native RPC.
        super().__init__(reason, completed_legs)

    def __str__(self) -> str:
        return str(self.args[0])

    @property
    def pickup_blocked(self) -> bool:
        """Neither the approach nor grasp depends on the destination."""
        return self.args[1] < 2


def start_pose_in_collision(reason: str) -> bool:
    return "start configuration is in collision" in reason.partition("\n")[0].lower()


def grasp_path_unreachable(reason: str) -> bool:
    detail = reason.splitlines()[0] if reason else ""
    return (
        spatial_error_code(detail) in RECOVERABLE_CODES
        or detail.startswith(("Cartesian approach duration ", "Planned endpoint misses target "))
    )


def collision_failure_context(scene: bytes, joints: dict[str, float]) -> dict[str, Any]:
    """Record just the native scene and start needed to replay a collision rejection."""
    obstacles, payload = pickle.loads(scene)
    return {
        "scene_sha256": hashlib.sha256(scene).hexdigest(),
        "start_joints_rad": dict(joints),
        "obstacles": [
            {"name": item.name, "type": str(item.obstacle_type),
             "frame_id": item.pose.frame_id, "position_m": item.pose.position.to_list(),
             "quaternion_xyzw": item.pose.orientation.to_list(),
             "dimensions_m": list(item.dimensions), "touch_links": list(item.touch_links)}
            for item in obstacles
        ],
        "payload": None if payload is None else {
            "object_id": payload.object_id, "revision": payload.revision,
            "parent_link": payload.parent_link, "size_m": list(payload.size),
            "xyz_m": list(payload.xyz), "rpy_rad": list(payload.rpy),
            "finger_links": list(payload.finger_links),
        },
        # Native Pink discards the colliding IK configuration on failure.
        "collision_pairs": None,
    }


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
    starts_at_contact: bool = False
    observation_revision: int | None = None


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



def plan_release_exit(
    worker: Any, model: Any, feedback: JointState, group: str, obstacle: Obstacle,
    target: PoseStamped, scene: bytes, *, release_pose: PoseStamped, rest: JointState | None = None,
    retain: Callable[[PlanResult, JointState, bytes], None] | None = None,
    retain_return: Callable[[PlanResult, JointState, bytes], None] | None = None,
    return_speed_scale: float | None = None,
) -> tuple[PoseStamped, PlanResult, PlanResult | None]:
    """Check withdrawal with only finger contact allowed and a fully clear endpoint."""
    obstacles, _ = pickle.loads(scene)
    if any(item.name == obstacle.name for item in obstacles):
        obstacles = [obstacle if item.name == obstacle.name else item for item in obstacles]
    else:
        obstacles = [*obstacles, obstacle]
    unloaded = pickle.dumps((obstacles, None), protocol=5)
    split_model, contacts = split_finger_sweeps(model)
    if split_model is not model or not contacts:
        raise ValueError("Released object requires separate finger sweep links")
    scoped = retreat_contact_scene(unloaded, obstacle.name, contacts)
    reason = "Withdrawal does not clear the released object"
    displacement = target.position - release_pose.position
    distance = float(np.linalg.norm(displacement.to_list()))
    if distance <= 0:
        raise ValueError("Withdrawal has no separation distance")
    offsets = (distance, distance - min(.025, distance / 2), distance + .025)
    for offset in offsets:
        goal = PoseStamped(
            frame_id=target.frame_id, orientation=target.orientation,
            position=release_pose.position + displacement * (offset / distance),
        )
        try:
            result = worker.call(
                "plan_absolute_cartesian", feedback, goal, group, scene=scoped,
            )
            if not result.succeeded or result.plan is None:
                reason = result.message or reason
                continue
            endpoint = result.plan.path[-1]
            if not worker.call("check_configuration", endpoint, scene=unloaded):
                continue
            returning = None
            if rest is not None:
                returning = worker.call(
                    "plan_to_joints", endpoint, {group: rest}, scene=unloaded, speed_scale=return_speed_scale,
                )
                if not returning.succeeded or returning.plan is None:
                    reason = returning.message or "Withdrawal has no checked return route"
                    continue
            if retain is not None:
                retain(result, feedback, scoped)
            if returning is not None and retain_return is not None:
                retain_return(returning, endpoint, unloaded)
            return goal, result, returning
        except ValueError as error:
            reason = str(error)
    raise ValueError(reason)


def join_checked_pickup(transit: PlanResult, insertion: PlanResult) -> PlanResult | None:
    """Keep the original timing of two arm-only plans with an exact stationary seam."""
    first, second = transit.plan, insertion.plan
    if not transit.succeeded or not insertion.succeeded or first is None or second is None:
        return None
    approach, contact = first.trajectory, second.trajectory
    if (
        first.group_ids != second.group_ids or approach.joint_names != contact.joint_names
        or not approach.joint_names or len(approach.points) < 2 or len(contact.points) < 2
        or len(approach.points) + len(contact.points) - 1 > 8192
    ):
        return None
    tail, head = approach.points[-1], contact.points[0]
    joints = len(approach.joint_names)
    if (
        tail.time_from_start != approach.duration or head.time_from_start != 0
        or len(tail.positions) != joints or tail.positions != head.positions
        or len(tail.velocities) != joints or len(head.velocities) != joints
        or not all(abs(velocity) <= 1e-12 for velocity in [*tail.velocities, *head.velocities])
    ):
        return None
    trajectory = JointTrajectory(
        joint_names=list(approach.joint_names),
        points=[
            *approach.points,
            *(
                TrajectoryPoint(
                    time_from_start=approach.duration + point.time_from_start,
                    positions=point.positions, velocities=point.velocities,
                )
                for point in contact.points[1:]
            ),
        ],
    )
    return replace(transit, plan=replace(
        first, plan_id=uuid4().hex, trajectory=trajectory,
        path=[*first.path, *second.path[1:]], planning_time=first.planning_time + second.planning_time,
        path_length=first.path_length + second.path_length,
    ))



def withdrawal_joint_margin(
    trajectory: JointTrajectory, limits: dict[str, tuple[float, float]],
) -> float:
    """Minimum spare travel to a soft joint limit along the checked withdrawal."""
    return min(
        (
            min(position - limits[name][0], limits[name][1] - position)
            for point in trajectory.points
            for name, position in zip(trajectory.joint_names, point.positions, strict=True)
            if name in limits
        ),
        default=0.0,
    )

def preview_placement_path(
    adapter: Any, group: str, paths: list[PlacementPath], *, fast_pregrasp: bool = False,
    retain_pickup: Callable[[PlanResult, JointState, bytes, bool], None] | None = None,
    rest: JointState | None = None,
    pickup_cache: PickupPreviewCache | None = None,
) -> dict[str, Any]:
    if fast_pregrasp and (len(paths) != 1 or paths[0].attachment_revision is not None):
        raise ValueError("Fast pregrasp requires one unladen pickup candidate")
    feedback = adapter.feedback
    if feedback is None or not -0.1 <= time.time() - feedback.ts <= 0.5:
        raise ValueError("Current joint feedback is unavailable")
    scene = adapter.scene_snapshot()
    obstacles, payload = pickle.loads(scene)
    initial = dict(zip(feedback.name, feedback.position, strict=True))
    initial_positions = tuple(initial.items())
    worker = adapter._get_worker(advisory=True)
    base_model = adapter.config.model
    current_model = base_model if payload is None else payload.model_config(base_model)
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
        pregrasp_plan = None
        insertion_plan = None
        insertion_scene = scene
        release_scene = scene
        failure_scene = scene
        failure_target = None
        withdrawal_margin = None

        def append_leg(name, result):
            nonlocal duration, names, completed_legs, pregrasp_plan, insertion_plan
            if not result.succeeded or result.plan is None:
                raise ValueError(result.message or "Unable to plan a preview segment")
            if name == "pregrasp":
                pregrasp_plan = result
            elif name == "grasp":
                insertion_plan = result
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

        def plan_leg(name, target, *, cartesian=False, snapshot=scene, model=current_model):
            nonlocal stage, failure_scene, failure_target
            stage = name
            failure_scene = snapshot
            failure_target = target
            state = JointState(ts=time.time(), name=list(joints), position=list(joints.values()))
            options = {"scene": snapshot, "planning_model": model}
            args: tuple[Any, ...]
            if cartesian:
                if name == "grasp" and retain_pickup is not None:
                    options["verify_grasp_limits"] = True
                action = "plan_absolute_cartesian"
                args = (target, group)
            else:
                action = "plan_to_poses_fast" if fast_pregrasp and name == "pregrasp" else "plan_to_poses"
                args = ({group: target},)
            if pickup_cache is None or name not in {"pregrasp", "grasp", "lift"}:
                append_leg(name, worker.call(action, state, *args, **options))
                return
            # A different measured start, scoped scene, contact target, or
            # search tier needs its own native check. Cache only advisory legs.
            key = (
                id(base_model), group, action, name, scene, snapshot, initial_positions,
                tuple(joints.items()), target.frame_id, tuple(target.position.to_list()),
                tuple(target.orientation.to_list()), retain_pickup is not None,
            )
            result = pickup_cache.get(key)
            if result is None:
                result = worker.call(action, state, *args, **options)
            append_leg(name, result)
            pickup_cache[key] = result
            pickup_cache.move_to_end(key)
            if len(pickup_cache) > 64:
                pickup_cache.popitem(last=False)

        try:
            transform = candidate.tcp_from_object
            if candidate.attachment_revision is not None:
                assert candidate.preplace is not None and candidate.place is not None
                if (payload is None or payload.object_id != candidate.object_id
                        or payload.revision != candidate.attachment_revision):
                    raise ValueError("Held attachment changed")
                plan_leg("preplace", candidate.preplace, snapshot=scene)
                plan_leg("place", candidate.place, cartesian=True, snapshot=scene)
            else:
                if payload is not None:
                    raise ValueError("Finish the held-object task before previewing a pickup")
                assert candidate.grasp and candidate.lift
                source_name = f"observed:{candidate.object_id}"
                carried_obstacles = [item for item in obstacles if item.name != source_name]
                source_count = len(obstacles) - len(carried_obstacles)
                if source_count > 1:
                    raise ValueError("Pickup collision proxy is ambiguous")
                if candidate.starts_at_contact:
                    # The measured start replaces the already completed approach
                    # and insertion. Keep stage indices aligned with pickup.
                    completed_legs = 2
                else:
                    assert candidate.pregrasp is not None
                    if source_count:
                        split_model, fingers = split_finger_sweeps(base_model)
                        if split_model is not base_model or not fingers:
                            raise ValueError("Pickup contact requires separate finger sweep links")
                        insertion_scene = retreat_contact_scene(scene, source_name, fingers)
                    plan_leg("pregrasp", candidate.pregrasp, snapshot=insertion_scene)
                    plan_leg("grasp", candidate.grasp, cartesian=True, snapshot=insertion_scene)
                carried = PayloadBox(
                    candidate.object_id, 1, tip, candidate.box_size,
                    tuple(transform[:3, 3]),
                    tuple(Rotation.from_matrix(transform[:3, :3]).as_euler("xyz")),
                    ("arm/tip_left", "arm/tip_right"),
                )
                carried_scene = pickle.dumps((carried_obstacles, carried), protocol=5)
                release_scene = carried_scene
                carried_model = carried.model_config(base_model)
                plan_leg("lift", candidate.lift, cartesian=True, snapshot=carried_scene, model=carried_model)
                if candidate.preplace is not None and candidate.place is not None:
                    plan_leg("preplace", candidate.preplace, snapshot=carried_scene, model=carried_model)
                    plan_leg("place", candidate.place, cartesian=True, snapshot=carried_scene, model=carried_model)
            if candidate.preplace is not None and candidate.place is not None:
                placed = released_box(
                    candidate.object_id, candidate.box_size, candidate.place.frame_id,
                    pose_matrix(candidate.place) @ transform,
                )
                stage = "retreat"
                state = JointState(ts=time.time(), name=list(joints), position=list(joints.values()))
                _, withdrawal, returning = plan_release_exit(
                    worker, base_model, state, group, placed, candidate.preplace, release_scene,
                    release_pose=candidate.place, rest=rest,
                )
                append_leg("retreat", withdrawal)
                assert withdrawal.plan is not None
                withdrawal_margin = withdrawal_joint_margin(
                    withdrawal.plan.trajectory, soft_joint_limits(base_model),
                )
                if returning is not None:
                    stage = "return"
                    append_leg("return", returning)
        except (RuntimeError, ValueError) as exc:
            reason = str(exc)
            if "collision" in reason.casefold() and stage != "retreat":
                try:
                    context = collision_failure_context(failure_scene, joints)
                except Exception:
                    logger.warning("Could not capture collision failure context", exc_info=True)
                else:
                    logger.info(
                        "OpenYAM collision failure context", object_id=candidate.object_id,
                        stage=stage, reason=reason,
                        target=(None if failure_target is None else {
                            "frame_id": failure_target.frame_id,
                            "position_m": failure_target.position.to_list(),
                            "quaternion_xyzw": failure_target.orientation.to_list(),
                        }), **context,
                    )
            first_leg = "pregrasp" if candidate.attachment_revision is None else "preplace"
            if stage == first_leg and start_pose_in_collision(reason):
                raise ValueError("Arm starts in collision") from exc
            if fast_pregrasp and stage == "pregrasp" and reason.startswith((
                "IK failed: NO_SOLUTION", "IK failed: JOINT_LIMITS", "IK failed: COLLISION",
            )):
                if scene != adapter.scene_snapshot():
                    raise ValueError("The planning scene changed during preview") from exc
                raise PreviewPregraspDeferred(reason) from exc
            if stage != "retreat" and not grasp_path_unreachable(reason):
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
        if retain_pickup is not None and pregrasp_plan is not None:
            joined = join_checked_pickup(pregrasp_plan, insertion_plan) if insertion_plan else None
            retain_pickup(
                joined or pregrasp_plan, feedback, insertion_scene if joined else scene,
                joined is not None,
            )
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
            "speed_scale": getattr(adapter.config, "default_speed_scale", None),
            **({"withdrawal_joint_margin_rad": withdrawal_margin} if withdrawal_margin is not None else {}),
        }
    if scene != adapter.scene_snapshot():
        raise ValueError("The planning scene changed during preview")
    raise PreviewCandidatesExhausted(error, deepest_failure)
