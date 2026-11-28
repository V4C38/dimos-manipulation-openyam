"""Compose the OpenYAM grasp stack and its agent from an explicit workspace."""

from __future__ import annotations

import os

from dimos.agents.agent import Agent, AgentConfig
from dimos.agents.mcp.mcp_server import McpServer
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.trajectory_task.trajectory_task import joint_trajectory_task
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.global_config import global_config
from dimos.hardware.sensors.camera.realsense.camera import RealSenseCamera
from dimos.manipulation.manipulation_skills import ManipulationSkills
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.manipulators.damiao.damiao_blueprint import (
    arm_connection,
    arm_declaration,
    arm_remaps,
)
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
from dimos.web.cockpit import Chat, Row, Video, cockpit
from openyam_coordinator_agentic.agent_prompts import OPENYAM_GRASP_AGENT_SYSTEM_PROMPT
from openyam_coordinator_agentic.collision_model import model_config
from openyam_coordinator_agentic.config import OpenYamWorkspaceConfig, load_workspace_config
from openyam_coordinator_agentic.dense_scene_registration import DenseObjectSceneRegistrationModule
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
    perception = config.perception.model_dump(exclude={"color_width", "color_height", "fps"})
    execution = config.grasp_execution.model_dump() | {
        "planning_frame": "world",
        "grasp_verification": config.grasp_execution.grasp_verification.model_dump()
        | {"empty_epsilon": config.empty_epsilon},
    }
    runtime_env = (
        {}
        if config.runtime_environment is None
        else {"UV_PROJECT_ENVIRONMENT": str(config.runtime_environment)}
    )
    return autoconnect(
        RealSenseCamera.blueprint(
            serial_number=config.camera_serial,
            width=config.perception.color_width,
            height=config.perception.color_height,
            fps=config.perception.fps,
            align_depth_to_color=True,
            enable_pointcloud=False,
            enable_imu=False,
        ),
        DenseObjectSceneRegistrationModule.blueprint(
            target_frame="world",
            distance_threshold=0.05,
            support_plane_z_m=config.bench_top_z_m,
            bench_center_m=config.bench_center_m,
            bench_size_m=config.bench_size_m,
            bench_quaternion_xyzw=config.bench_quaternion_xyzw,
            **perception,
        ),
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
            default_speed_scale=1.0,
            linear_speed_scale=1.0,
            obstacles=workspace_obstacles(config),
            gripper_tasks={"manipulator": "arm_gripper"},
            **config.approach_planning.model_dump(),
            **manipulation_options,
        ),
        workflow_cls.blueprint(
            collision_model=config.collision_model,
            gripper=config.gripper,
            grasp_frame_to_tcp=config.grasp_frame_to_tcp,
            support_plane_z_m=config.bench_top_z_m,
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


openyam_grasp_graspgenx = make_openyam_grasp_graspgenx(load_workspace_config())

openyam_grasp_graspgenx_agent = autoconnect(
    openyam_grasp_graspgenx,
    McpServer.blueprint(),
    Agent.blueprint(
        system_prompt=OPENYAM_GRASP_AGENT_SYSTEM_PROMPT,
        model=os.environ.get("OPENYAM_LLM_MODEL", AgentConfig().model),
    ),
    cockpit(layout=Row(Video("color_image", title="Workspace camera"), Chat(title="Agent chat"))),
).global_config(n_workers=8)
