"""Agentic AR composition with one native execution owner and task-only tools."""

from __future__ import annotations

import os
from typing import Any

from dimos.agents.agent import AgentConfig
from dimos.agents.mcp.mcp_server import McpServer
from dimos.ar.manipulation.model import ReferencePose
from dimos.ar.manipulation.module import ARManipulationModule, ARManipulationModuleConfig
from dimos.ar.manipulation.planner_worker import PlanningWorkerSpec
from dimos.ar.manipulation.task_coordinator import TaskOpenYamCoordinator
from dimos.ar.module import ARModule, LocalizationConfig, LocalizationProviderConfig
from dimos.ar.robot.profiles.profile import FiducialMarkerMount, RobotName
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from openyam_coordinator_agentic.blueprints.grasp import make_openyam_grasp_graspgenx
from openyam_coordinator_agentic.collision_model import model_config
from openyam_coordinator_agentic.config import OpenYamWorkspaceConfig, load_workspace_config
from openyam_coordinator_agentic.intent_module import ManipulationIntentModule
from openyam_coordinator_agentic.model_assets import prepare_ar_model_asset
from openyam_coordinator_agentic.task_agent import ARTaskGuardedAgent
from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule
from openyam_coordinator_agentic.workspace_module import (
    WorkspaceManipulationConfig,
    WorkspaceManipulationModule,
)


class ARCheckedManipulationConfig(ARManipulationModuleConfig, WorkspaceManipulationConfig):
    pass


class ARCheckedManipulationModule(ARManipulationModule, WorkspaceManipulationModule):
    """One native owner with passive bench feedback and configured AR workers."""

    config: ARCheckedManipulationConfig


def make_openyam_ar_grasp_agent(config: OpenYamWorkspaceConfig) -> Blueprint:
    profile = config
    selected = model_config(config.collision_model, robot="arm")
    selected.model = config.planning_model(selected.model)
    asset = prepare_ar_model_asset(config.collision_model, selected.model.load().xml)
    worker_configuration: dict[str, Any] = config.approach_planning.model_dump()
    worker = PlanningWorkerSpec(
        module_class="openyam_coordinator_agentic.checked_motion:CheckedPlanningModule",
        configuration=worker_configuration,
    )
    stack = make_openyam_grasp_graspgenx(
        config,
        include_skills=False,
        coordinator_cls=TaskOpenYamCoordinator,
        manipulation_cls=ARCheckedManipulationModule,
        workflow_cls=TaskBoundPickAndPlaceModule,
        manipulation_options={
            "planning_worker_spec": worker,
            "following_tasks": {},
            "model_visual_profile": asset["model_visual_profile"],
            "model_asset_url": asset["asset_url"],
        },
    )
    return autoconnect(
        stack,
        ManipulationIntentModule.blueprint(),
        ARModule.blueprint(
            robot=RobotName.OPENYAM,
            agent=True,
            localization=LocalizationConfig(
                providers=[LocalizationProviderConfig(type="fiducial_marker")]
            ),
            stationary_base=ReferencePose(),
            fiducial_marker_mounts=[
                FiducialMarkerMount(
                    marker_id=profile.calibration_tag_id,
                    size_m=profile.calibration_tag_size_m,
                    position=tuple(profile.calibration_tag_center_from_arm_axis_m),
                    orientation=tuple(profile.calibration_tag_quaternion_xyzw),
                )
            ],
        ),
        McpServer.blueprint(),
        ARTaskGuardedAgent.blueprint(
            model=os.environ.get("OPENYAM_LLM_MODEL", AgentConfig().model),
            system_prompt=(
                "Execute accepted spatial_task references with execute_manipulation_task(task_id). "
                "The immutable reference owns the object and full destination pose. Never invent "
                "a destination, substitute an object, or retry a terminal failed task. Report the "
                "measured outcome. A new user attempt needs a newly staged target revision."
            ),
        ),
    ).global_config(n_workers=10)


openyam_ar_grasp_agent = make_openyam_ar_grasp_agent(load_workspace_config())
