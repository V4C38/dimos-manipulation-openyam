"""Compose the OpenYAM grasp stack from an explicit workspace."""

from __future__ import annotations

from dimos.ar.manipulation.model_config import safe_openyam_model
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
from openyam_coordinator_agentic.blueprints.bench import camera_and_scene
from openyam_coordinator_agentic.collision_model import model_config
from openyam_coordinator_agentic.config import OpenYamWorkspaceConfig
from openyam_coordinator_agentic.grasping.grasp_gen_x.module import ConfiguredGraspGenXModule
from openyam_coordinator_agentic.model_roles import safe_home
from openyam_coordinator_agentic.openyam_adapter import (
    OpenYamDiagnosticCoordinator,
    configured_connection,
)
from openyam_coordinator_agentic.pick_and_place_module import OpenYamPickAndPlaceModule
from openyam_coordinator_agentic.workspace_geometry import workspace_obstacles
from openyam_coordinator_agentic.workspace_module import (
    WorkspaceManipulationModule,
    WorkspaceMountModule,
)


def scaled_approach_config(config: OpenYamWorkspaceConfig) -> dict:
    """Apply the bench speed scale once for both the owner and planning worker."""
    return config.approach_planning.model_dump() | {
        "approach_speed_m_s": config.approach_planning.approach_speed_m_s * config.arm_speed_scale,
        "approach_acceleration_m_s2": (
            config.approach_planning.approach_acceleration_m_s2 * config.arm_speed_scale**2
        ),
    }


def make_openyam_grasp_graspgenx(
    config: OpenYamWorkspaceConfig,
    *,
    coordinator_cls=OpenYamDiagnosticCoordinator,
    include_skills: bool = True,
    manipulation_cls=WorkspaceManipulationModule,
    workflow_cls=OpenYamPickAndPlaceModule,
    manipulation_options: dict | None = None,
    following: bool = False,
) -> Blueprint:
    """Assemble the hardware-backed stack without starting any module."""
    mount = config.camera_mount()
    # Resolve the shared LCM encoder before parallel module deployment.
    mount.lcm_encode()
    model = model_config(config.collision_model, robot="arm").model_copy(
        update={
            "base_pose": PoseStamped(frame_id="world"),
            "home_joints": list(
                safe_home(
                    config.collision_model,
                    config.home_joints,
                    limits=config.planning_joint_limits_rad,
                )
            ),
        }
    )
    model.model = config.planning_model(model.model)
    # Plan within the same native command limits enforced by the controller.
    # The calibrated collision URDF can otherwise advertise a wider interval.
    model = safe_openyam_model(model)
    if following:
        from dimos.ar.manipulation.payload import split_finger_sweeps

        model, _ = split_finger_sweeps(model)
    protected = following and not global_config.simulation
    connection = configured_connection(config, protected=protected)
    declaration = arm_declaration(connection)
    jaw = OPENYAM_GRIPPER_JOINT.removeprefix(f"{declaration.source}/")
    gripper_travel = connection.robot.gripper_travel()[jaw]
    if protected:
        from dimos.ar.manipulation.model_config import soft_joint_limits

        connection_blueprint = connection.blueprint(
            instance_name="DiagnosticOpenYamConnection",
            **declaration.model_dump(exclude={"instance_name"}),
            safety_limits=soft_joint_limits(model),
        )
    else:
        connection_blueprint = arm_connection(connection)
    pose_groups = [group for group in model.planning_groups if following and group.tip_link]
    following_tasks = {group.name: f"ar_follow_{group.name}" for group in pose_groups}
    manipulation_options = dict(manipulation_options or {})
    coordinator_options = {}
    if following:
        manipulation_options["following_tasks"] = following_tasks
        manipulation_options["gripper_feedback_travel"] = gripper_travel
        coordinator_options["require_motor_protection"] = protected
    execution = config.grasp_execution.model_dump() | {
        "planning_frame": "world",
        "grasp_verification": config.grasp_execution.grasp_verification.model_dump()
        | {"empty_epsilon": config.empty_epsilon},
    }
    approach = scaled_approach_config(config)
    runtime_env = (
        {}
        if config.runtime_environment is None
        else {"UV_PROJECT_ENVIRONMENT": str(config.runtime_environment)}
    )
    return autoconnect(
        *camera_and_scene(config),
        ConfiguredGraspGenXModule.blueprint(
            gripper=config.gripper,
            grasp_frame_to_tcp=config.grasp_frame_to_tcp,
            max_candidates=config.graspgenx.num_samples,
            extra_env=runtime_env,
            **config.graspgenx.model_dump(),
        ),
        WorkspaceMountModule.blueprint(mount=mount),
        manipulation_cls.blueprint(
            model=model,
            world_frame="world",
            static_transforms=[mount],
            visualization={"backend": "viser"},
            default_speed_scale=config.arm_speed_scale,
            linear_speed_scale=config.arm_speed_scale,
            obstacles=workspace_obstacles(config),
            gripper_tasks={"manipulator": "arm_gripper"},
            **approach,
            **manipulation_options,
        ),
        workflow_cls.blueprint(
            collision_model=config.collision_model,
            gripper=config.gripper,
            grasp_frame_to_tcp=config.grasp_frame_to_tcp,
            support_plane_z_m=config.bench_top_z_m,
            camera_position_m=config.camera_translation_m,
            max_scene_skew_s=config.perception.max_rgb_depth_skew_s,
            quality=config.grasp_quality,
            **execution,
        ),
        *([ManipulationSkills.blueprint()] if include_skills else []),
        coordinator_cls.blueprint(
            instance_name="ControlCoordinator",
            connections=[declaration],
            tasks=[
                joint_trajectory_task([*model.joint_names, OPENYAM_GRIPPER_JOINT]),
                TaskConfig(
                    name="arm_gripper",
                    type="gripper",
                    joint_names=[OPENYAM_GRIPPER_JOINT],
                    priority=20,
                    params={"open_at": "lower" if gripper_travel[1] < gripper_travel[0] else "upper"},
                ),
                *[
                    TaskConfig(
                        name=following_tasks[group.name],
                        type="ar_cartesian_ik",
                        joint_names=list(group.joint_names),
                        priority=20,
                        params={"robot_model": model, "target_frame": group.tip_link},
                    )
                    for group in pose_groups
                ],
            ],
            **coordinator_options,
        ),
        connection_blueprint,
    ).remappings(arm_remaps(connection, coordinator_cls))
