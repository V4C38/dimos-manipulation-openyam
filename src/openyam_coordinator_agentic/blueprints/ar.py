"""Agentic AR composition with one native execution owner and task-only tools."""

from __future__ import annotations

from collections import deque
import math
import os
import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.agents.agent import AgentConfig
from dimos.agents.mcp.mcp_server import McpServer
from dimos.ar.manipulation.model import describe_model
from dimos.ar.manipulation.model_config import make_ar_openyam_model
from dimos.ar.manipulation.module import ARManipulationModule, ARManipulationModuleConfig
from dimos.ar.manipulation.planner_worker import PlanningWorkerSpec
from dimos.ar.manipulation.task_coordinator import FencedExecutionPort, TaskOpenYamCoordinator
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.manipulation.planning.groups.models import PlanningGroup
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
from openyam_coordinator_agentic.blueprints.bench import bench_ar
from openyam_coordinator_agentic.blueprints.grasp import make_openyam_grasp_graspgenx
from openyam_coordinator_agentic.config import OpenYamWorkspaceConfig, load_workspace_config
from openyam_coordinator_agentic.intent_module import ManipulationIntentModule
from openyam_coordinator_agentic.placement_preview import PlacementPath, preview_placement_path
from openyam_coordinator_agentic.spatial_scan import SpatialScanModule
from openyam_coordinator_agentic.task_agent import ARTaskGuardedAgent
from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule
from openyam_coordinator_agentic.workspace_module import (
    WorkspaceManipulationConfig,
    WorkspaceManipulationModule,
)

_JAW_HISTORY_LIMIT = 1024


class ARCheckedManipulationConfig(ARManipulationModuleConfig, WorkspaceManipulationConfig):
    gripper_feedback_travel: tuple[float, float]


class ARCheckedManipulationModule(ARManipulationModule, WorkspaceManipulationModule):
    """One native owner with passive bench feedback and configured AR workers."""

    config: ARCheckedManipulationConfig
    _control_coordinator: TaskOpenYamCoordinator
    gripper_feedback_joint_state: In[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._jaw_feedback_lock = threading.Lock()
        self._jaw_feedback: deque[tuple[float, float | None]] = deque(maxlen=_JAW_HISTORY_LIMIT)

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(
            self.gripper_feedback_joint_state.subscribe(self._record_jaw_acquisition)
        ))

    def _record_jaw_acquisition(self, sample: JointState) -> None:
        # The connection publishes before the control coordinator merges and
        # restamps its cached state.
        if (
            not -0.1 <= time.time() - sample.ts <= self.config.feedback_max_age_s
            or len(sample.name) != len(sample.position)
            or sample.name.count(OPENYAM_GRIPPER_JOINT) != 1
        ):
            return
        position = float(sample.position[sample.name.index(OPENYAM_GRIPPER_JOINT)])
        closed, opened = self.config.gripper_feedback_travel
        opening = (position - closed) / (opened - closed)
        with self._jaw_feedback_lock:
            if not self._jaw_feedback or sample.ts > self._jaw_feedback[-1][0]:
                valid_opening = opening if math.isfinite(opening) and 0 <= opening <= 1 else None
                self._jaw_feedback.append((sample.ts, valid_opening))

    def _get_group_gripper_measurement(self, group: PlanningGroup) -> tuple[float, float | None]:
        if not self._group_gripper_task(group):
            return 0.0, None
        with self._jaw_feedback_lock:
            return self._jaw_feedback[-1] if self._jaw_feedback else (0.0, None)

    def _get_group_gripper_measurements_since(
        self, group: PlanningGroup, after_ts: float,
    ) -> list[tuple[float, float | None]]:
        if not self._group_gripper_task(group):
            return []
        with self._jaw_feedback_lock:
            return [sample for sample in self._jaw_feedback if sample[0] > after_ts]

    def _initialize_execution(self) -> None:
        super()._initialize_execution()
        self._execution_manager._coordinator = FencedExecutionPort(self._control_coordinator)

    @rpc
    def ar_preview_placement(
        self, group: str, paths: list[PlacementPath], *, fast_pregrasp: bool = False,
    ) -> dict[str, Any]:
        return preview_placement_path(self._adapter, group, paths, fast_pregrasp=fast_pregrasp)

    @rpc
    def ar_check_pick_from_contact(self, group: str, path: PlacementPath) -> None:
        if not path.starts_at_contact:
            raise ValueError("A measured contact path is required")
        preview_placement_path(self._adapter, group, [path])

    @rpc
    def ar_prepare_pick_transit(self, context: Any, path: PlacementPath) -> dict[str, Any]:
        if path.pregrasp is None or path.grasp is None or path.attachment_revision is not None:
            raise ValueError("Pickup transit requires an unladen grasp candidate")

        offered_pickup_id = None
        offered_joined = False

        def checked_transit():
            checked = None

            def retain(plan, feedback, scene, joined):
                nonlocal checked, offered_pickup_id, offered_joined
                checked = plan, feedback, scene
                offered_pickup_id = plan.plan.plan_id
                offered_joined = joined

            # An advisory plan uses the native module's default speed. Always
            # compare the resulting start and scene in the execution owner.
            preview_placement_path(
                self._adapter, context.group_id, [path], retain_pickup=retain,
            )
            return checked

        def wire(pose):
            return {"position": pose.position.to_list(), "orientation": pose.orientation.to_list()}

        result = dict(self._runtime.task_command(
            context, "plan_grasp_transit",
            {"pregrasp": wire(path.pregrasp), "grasp": wire(path.grasp)},
            checked_transit=checked_transit,
        ))
        reused = offered_pickup_id is not None and result.get("plan_id") == offered_pickup_id
        result["_pickup_path_reused"] = reused
        result["_pickup_contact_joined"] = reused and offered_joined
        return result


def make_openyam_ar_grasp_agent(config: OpenYamWorkspaceConfig) -> Blueprint:
    worker_configuration: dict[str, Any] = config.approach_planning.model_dump()
    worker = PlanningWorkerSpec(
        module_class="openyam_coordinator_agentic.checked_motion:CheckedPlanningModule",
        configuration=worker_configuration,
        execution_payload_overlay=True,
    )
    asset_model = make_ar_openyam_model().model
    # The GLB stores link-local mesh geometry. Its existing signature identifies
    # that asset, while the descriptor revision identifies calibrated kinematics.
    asset_signature = describe_model(asset_model.load().xml, None)["visual_signature"]
    stack = make_openyam_grasp_graspgenx(
        config,
        include_skills=False,
        coordinator_cls=TaskOpenYamCoordinator,
        manipulation_cls=ARCheckedManipulationModule,
        workflow_cls=TaskBoundPickAndPlaceModule,
        following=True,
        manipulation_options={
            "planning_worker_spec": worker,
            "display_model": config.calibrated_joint_origins(asset_model),
            "model_visual_profile": "openyam",
            "model_asset_url": "/models/openyam.glb",
            "model_asset_signature": asset_signature,
            "gripper_joint_names": [OPENYAM_GRIPPER_JOINT],
            "joint_arrival_tolerance_rad": 0.05,
        },
    ).remappings([(ARCheckedManipulationModule, "gripper_feedback_joint_state", "joint_state")])
    return autoconnect(
        stack,
        ManipulationIntentModule.blueprint(),
        SpatialScanModule.blueprint(),
        bench_ar(config, agent=True),
        McpServer.blueprint(),
        ARTaskGuardedAgent.blueprint(
            model=os.environ.get("OPENYAM_LLM_MODEL", AgentConfig().model),
            system_prompt=(
                "For an explicit request to reset or stop the arm, or to open or close the "
                "gripper, call ar_arm_command and report its result. These operations do "
                "not require a spatial task. "
                "Execute accepted spatial_task references with execute_manipulation_task(task_id). "
                "The immutable reference owns the object and full destination pose. Never invent "
                "a destination, substitute an object, or retry a terminal failed task. Report the "
                "measured outcome. A new user attempt needs a newly staged target revision."
            ),
        ),
    ).global_config(n_workers=10)


openyam_ar_intent_agentic = make_openyam_ar_grasp_agent(load_workspace_config())
