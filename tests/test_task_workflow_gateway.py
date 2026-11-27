"""Every materialized workflow leg must present and execute one retained plan."""

from dataclasses import replace
import time
from types import SimpleNamespace

from dimos.ar.manipulation.task import TaskContext
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic.task_workflow import WorkflowGateway


class NativeRuntime:
    def __init__(self):
        self.context = TaskContext(
            "task", 3, "actor", "manipulator", "control", time.monotonic() + 5
        )
        self.effects = []
        self.counter = 0
        self.plans = {}

    def ar_task_read(self, context, action, body):
        assert context.identity == self.context.identity
        if action == "task_context":
            return self.context
        if action == "operation_status":
            return {"execution": "completed"}
        if action == "check_grasp_path":
            return SimpleNamespace(success=True)
        raise AssertionError(action)

    def ar_task_command(self, context, action, body):
        assert context == self.context
        if action.startswith("plan_"):
            self.counter += 1
            plan = {
                "plan_id": str(self.counter),
                "trajectory": [{"time": 0, "positions": [0]}, {"time": 1, "positions": [0.2]}],
                "joint_names": ["arm/yam_joint1"],
            }
            self.plans[plan["plan_id"]] = plan
            return plan
        self.effects.append((action, body))
        return {"status": "completed"}

    def ar_task_retire(self, context):
        self.context = replace(self.context, deadline=time.monotonic() - 1)


class Presentation:
    def __init__(self):
        self.presented = []
        self.accept = True
        self.on_present = lambda: None

    def ar_present_retained_plan(self, task_id, plan):
        self.presented.append((task_id, plan))
        self.on_present()
        return self.accept


def gateway():
    runtime = NativeRuntime()
    presentation = Presentation()
    return WorkflowGateway(runtime, runtime.context, presentation), runtime, presentation


def test_pose_joint_and_cartesian_legs_preview_exact_executed_plan():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    assert port.execute().succeeded
    assert port.plan_to_joints(
        {"manipulator": JointState(name=["arm/yam_joint1"], position=[0.3])}
    ).succeeded
    assert port.execute().succeeded
    assert port.move_to_contact(PoseStamped(frame_id="world"), "manipulator").success
    assert len(presentation.presented) == 3
    assert [runtime.plans[body["plan_id"]] for action, body in runtime.effects] == [
        plan for _, plan in presentation.presented
    ]
    assert all(action == "execute_retained_plan" for action, _ in runtime.effects)


def test_stop_while_previewing_prevents_dispatch():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    presentation.on_present = port.retire
    assert not port.execute().succeeded
    assert runtime.effects == []


def test_failed_presentation_prevents_dispatch():
    port, runtime, presentation = gateway()
    assert port.plan_to_poses({"manipulator": PoseStamped(frame_id="world")}).succeeded
    presentation.accept = False
    assert not port.execute().succeeded
    assert runtime.effects == []


def test_authoritative_heartbeat_refreshes_worker_context_without_new_task_generation():
    port, runtime, _ = gateway()
    runtime.context = replace(runtime.context, deadline=time.monotonic() + 10)
    assert port.current()
    assert port.context == runtime.context
    assert port.context.task_generation == 3


def test_advisory_contact_is_never_executed_as_a_motion_leg():
    port, runtime, presentation = gateway()
    pose = PoseStamped(frame_id="world")
    result = port.check_grasp_path(pose, pose, "manipulator")
    assert result.success
    assert presentation.presented == []
    assert runtime.effects == []
    assert port.execute_grasp_transit(result.metadata["plan_id"], "manipulator").success
    assert len(presentation.presented) == 1


def test_full_pose_placement_uses_frozen_object_transform_and_acknowledged_release():
    import numpy as np
    from scipy.spatial.transform import Rotation

    from openyam_coordinator_agentic.manipulation_intent import (
        AcceptedIntent,
        HeldObject,
        rigid_matrix,
    )
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule, pose_matrix

    target = np.eye(4)
    target[:3, :3] = Rotation.from_euler("xyz", [0.3, -0.2, 1.1]).as_matrix()
    target[:3, 3] = [0.4, -0.2, 0.3]
    tcp_object = np.eye(4)
    tcp_object[:3, 3] = [0.02, 0.01, -0.08]
    intent = AcceptedIntent(
        "task",
        3,
        "actor",
        "manipulator",
        "control",
        "cup",
        1,
        2,
        "map",
        "odom",
        rigid_matrix(target),
        rigid_matrix(np.eye(4)),
        (0.05, 0.06, 0.1),
    )
    held = HeldObject("cup", 1, rigid_matrix(tcp_object), (0.05, 0.06, 0.1), 1)
    runtime = NativeRuntime()
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(planning_frame="world", pregrasp_offset=0.1)
    engine._task_runtime = runtime
    records = []
    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda task_id, value: records.append((task_id, value)),
        ar_publish_observed_scene=lambda: None,
    )
    engine._scene = SimpleNamespace(retire_released_object=lambda _: None)
    engine._attach_payload = lambda group: None
    reached = []
    engine._move = lambda pose, group: reached.append(pose) or None
    engine._servo = lambda start, end, group: reached.append(end) or None
    engine._await_pose = lambda *args, **kwargs: None
    engine._open_gripper = lambda *args: None
    result, remaining = engine.run_accepted_intent(intent, runtime.context, held)
    assert result.success and remaining is None
    # preplace, target, retract: complete target orientation is retained.
    assert np.allclose(pose_matrix(reached[1]) @ tcp_object, target)
    assert records == [("task", None)]
    assert runtime.effects == [("set_payload", {"payload": None})]


def test_pending_closure_is_recorded_before_rpc_and_survives_lost_reply(monkeypatch):
    import numpy as np
    import pytest

    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent, rigid_matrix
    from openyam_coordinator_agentic.pick_and_place_module import OpenYamPickAndPlaceModule
    from openyam_coordinator_agentic.task_workflow import TaskBoundPickAndPlaceModule

    identity = rigid_matrix(np.eye(4))
    intent = AcceptedIntent(
        "task",
        3,
        "actor",
        "manipulator",
        "control",
        "cup",
        1,
        2,
        "map",
        "odom",
        identity,
        identity,
        (0.05, 0.06, 0.1),
    )
    engine = object.__new__(TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(grasp_verification=SimpleNamespace(closed_position=0))
    engine._accepted_intent = intent
    engine._held_context = None
    events = []
    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda task_id, held: events.append(("context", held.state)),
        ar_publish_observed_scene=lambda: None,
    )
    engine._scene = SimpleNamespace(set_object_state=lambda *_: None)
    engine._manipulation = SimpleNamespace(
        get_state=lambda: SimpleNamespace(
            groups={"manipulator": SimpleNamespace(end_effector_pose=PoseStamped(frame_id="world"))}
        )
    )

    def lost_reply(*args, **kwargs):
        events.append(("effect", "close"))
        raise TimeoutError("closure may have reached coordinator")

    monkeypatch.setattr(OpenYamPickAndPlaceModule, "_command_and_settle", lost_reply)
    with pytest.raises(TimeoutError):
        engine._command_and_settle(0, "manipulator")
    assert events[:2] == [("context", "uncertain"), ("effect", "close")]
    assert engine._held_context.object_id == "cup"
    assert engine._held_context.state == "uncertain"
