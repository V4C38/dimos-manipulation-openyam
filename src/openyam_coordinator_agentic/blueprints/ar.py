"""Agentic AR composition with one native execution owner and task-only tools."""

from __future__ import annotations

import hashlib
import math
import os
import threading
import time
from types import SimpleNamespace
from typing import Any

from reactivex.disposable import Disposable

from dimos.agents.agent import AgentConfig
from dimos.agents.mcp.mcp_server import McpServer
from dimos.ar.manipulation.model import ReferencePose, describe_model
from dimos.ar.manipulation.model_config import make_ar_openyam_model
from dimos.ar.manipulation.module import ARManipulationModule, ARManipulationModuleConfig
from dimos.ar.manipulation.planner_worker import PlanningWorker, PlanningWorkerSpec
from dimos.ar.manipulation.task_coordinator import FencedExecutionPort, TaskOpenYamCoordinator
from dimos.ar.module import ARModule, LocalizationConfig, LocalizationProviderConfig
from dimos.ar.robot.profiles.profile import FiducialMarkerMount, RobotName
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.core import rpc
from dimos.core.stream import In
from dimos.manipulation.planning.groups.models import PlanningGroup
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.manipulators.openyam.joints import OPENYAM_GRIPPER_JOINT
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
        self._jaw_feedback: tuple[float, float | None] = (0.0, None)
        self._preparation_lock = threading.Lock()
        self._preparation_worker: PlanningWorker | None = None
        self._preparation_closed = False
        self._preparation_model_signature = hashlib.sha256(
            self.config.model.model.load().xml.encode()
        ).hexdigest()

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(
            self.gripper_feedback_joint_state.subscribe(self._record_jaw_acquisition)
        ))
        self.register_disposable(Disposable(self._close_preparation_worker))
        threading.Thread(target=self._start_preparation_worker, daemon=True).start()

    def _start_preparation_worker(self) -> None:
        try:
            worker = PlanningWorker(self.config.model_copy(deep=True), advisory=True)
        except (RuntimeError, OSError, TimeoutError):
            # Background preparation is optional and must not impair normal requests.
            return
        with self._preparation_lock:
            if not self._preparation_closed:
                self._preparation_worker = worker
                return
        worker.close()

    def _close_preparation_worker(self) -> None:
        with self._preparation_lock:
            self._preparation_closed = True
            worker, self._preparation_worker = self._preparation_worker, None
        if worker is not None:
            worker.close()

    @rpc
    def ar_placement_preview_state(self) -> dict[str, Any] | None:
        adapter = self._adapter
        if not adapter.ready:
            return None
        return self._placement_preview_state(adapter.feedback, adapter.scene_snapshot())

    def _placement_preview_state(
        self, feedback: JointState | None, scene: bytes,
    ) -> dict[str, Any] | None:
        if feedback is None or not -0.1 <= time.time() - feedback.ts <= self.config.feedback_max_age_s:
            return None
        return {
            "joints": dict(zip(feedback.name, feedback.position, strict=True)),
            "scene": hashlib.sha256(scene).hexdigest(),
            "generation": self._adapter._planning_generation,
            "model": self._preparation_model_signature,
        }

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
            if sample.ts > self._jaw_feedback[0]:
                valid_opening = opening if math.isfinite(opening) and 0 <= opening <= 1 else None
                self._jaw_feedback = (sample.ts, valid_opening)

    def _get_group_gripper_measurement(self, group: PlanningGroup) -> tuple[float, float | None]:
        if not self._group_gripper_task(group):
            return 0.0, None
        with self._jaw_feedback_lock:
            return self._jaw_feedback

    def _initialize_execution(self) -> None:
        super()._initialize_execution()
        self._execution_manager._coordinator = FencedExecutionPort(self._control_coordinator)

    @rpc
    def ar_preview_placement(
        self, group: str, paths: list[PlacementPath], *, fast_pregrasp: bool = False,
        speculative: bool = False,
    ) -> dict[str, Any]:
        if not speculative:
            return preview_placement_path(self._adapter, group, paths, fast_pregrasp=fast_pregrasp)
        with self._preparation_lock:
            worker = self._preparation_worker
        native = self._adapter
        if worker is None or worker.closed or not native.ready:
            raise ValueError("Preparation unavailable")
        feedback, scene = native.feedback, native.scene_snapshot()
        before = self._placement_preview_state(feedback, scene)
        if before is None:
            raise ValueError("Preparation unavailable")
        adapter = SimpleNamespace(
            feedback=feedback, config=native.config, scene_snapshot=lambda: scene,
            _get_worker=lambda **_: worker, list_planning_groups=native.list_planning_groups,
        )
        result = preview_placement_path(adapter, group, paths, fast_pregrasp=fast_pregrasp)
        if before != self.ar_placement_preview_state():
            raise ValueError("Planning start or scene changed during preparation")
        result["_prepared_state"] = before
        return result

    @rpc
    def ar_prepare_pick_transit(self, context: Any, path: PlacementPath) -> dict[str, Any]:
        if path.pregrasp is None or path.grasp is None or path.attachment_revision is not None:
            raise ValueError("Pickup transit requires an unladen grasp candidate")

        def checked_transit():
            checked = None

            def retain(plan, feedback, scene):
                nonlocal checked
                checked = plan, feedback, scene

            # An advisory plan uses the native module's default speed. Always
            # compare the resulting start and scene in the execution owner.
            preview_placement_path(
                self._adapter, context.group_id, [path], retain_pregrasp=retain,
            )
            return checked

        def wire(pose):
            return {"position": pose.position.to_list(), "orientation": pose.orientation.to_list()}

        return dict(self._runtime.task_command(
            context, "plan_grasp_transit",
            {"pregrasp": wire(path.pregrasp), "grasp": wire(path.grasp)},
            checked_transit=checked_transit,
        ))


def make_openyam_ar_grasp_agent(config: OpenYamWorkspaceConfig) -> Blueprint:
    profile = config
    worker_configuration: dict[str, Any] = config.approach_planning.model_dump()
    worker = PlanningWorkerSpec(
        module_class="openyam_coordinator_agentic.checked_motion:CheckedPlanningModule",
        configuration=worker_configuration,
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
        ARModule.blueprint(
            robot=RobotName.OPENYAM,
            agent=True,
            localization=LocalizationConfig(
                providers=[LocalizationProviderConfig(type="fiducial_marker")]
            ),
            stationary_base=ReferencePose(),
            workbench_camera=ReferencePose(
                position=profile.camera_translation_m, orientation=profile.camera_quaternion_xyzw
            ),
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


openyam_ar_grasp_agent = make_openyam_ar_grasp_agent(load_workspace_config())
