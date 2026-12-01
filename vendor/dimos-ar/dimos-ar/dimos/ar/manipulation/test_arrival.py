from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from dimos.ar.manipulation.operation import (
    ActiveOperation,
    DeferredGripper,
    EndpointSamplesUnavailableError,
    ManipulationOperation,
)
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState


def test_near_endpoint_requires_fresh_settled_feedback_and_confirmed_stop(monkeypatch):
    clock = [10.0]
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.monotonic", lambda: clock[0])
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.time", lambda: 100.1)
    target = SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    observed = SimpleNamespace(
        end_effector_pose=SimpleNamespace(
            position=SimpleNamespace(x=0.009, y=0.0, z=0.0), orientation=target.orientation
        ),
        joints=SimpleNamespace(ts=100.0),
    )
    backend = Mock(endpoint_status=(False, 0.0))
    backend.get_state.return_value = SimpleNamespace(
        execution_status=SimpleNamespace(name="EXECUTING"), groups={"arm": observed}
    )
    backend.cancel.return_value = SimpleNamespace(status=SimpleNamespace(name="ABORTED"))
    operation = ManipulationOperation(
        active=ActiveOperation(
            id="move", kind="executing", endpoint_pose=target, group="arm", started_at=0.0
        ),
        plan={"duration": 1.0},
    )
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    clock[0] += 0.4
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    observed.joints.ts = 98.0
    clock[0] += 0.2
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    observed.joints.ts = 100.0
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    clock[0] += 0.6
    observed.joints.ts = 100.01
    backend.cancel.return_value.status.name = "UNCERTAIN"
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    observed.joints.ts = 100.02
    backend.cancel.return_value.status.name = "ABORTED"
    assert operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    assert operation.completed_id == "move"
    assert operation.id is None


@pytest.mark.parametrize("positions", [(0.04, 0.04), (0.044, 0.047)])
def test_final_endpoint_stall_retires_execution_without_applying_gripper(monkeypatch, positions):
    clock = [10.0]
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.monotonic", lambda: clock[0])
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.time", lambda: 100.2)
    target = SimpleNamespace(
        position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    observed = SimpleNamespace(
        end_effector_pose=SimpleNamespace(
            position=SimpleNamespace(x=0.04, y=0.0, z=0.0), orientation=target.orientation
        ),
        joints=SimpleNamespace(ts=100.0),
    )
    backend = Mock(endpoint_status=(True, 0.0))
    backend.get_state.return_value = SimpleNamespace(
        execution_status=SimpleNamespace(name="EXECUTING"), groups={"arm": observed}
    )
    backend.cancel.return_value = SimpleNamespace(status=SimpleNamespace(name="ABORTED"))
    operation = ManipulationOperation(
        active=ActiveOperation(
            id="move",
            kind="executing",
            endpoint_pose=target,
            group="arm",
            started_at=0,
            final_gripper=DeferredGripper("arm", 1, {"joint": 0.5}),
        )
    )
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    clock[0] += 1.0
    observed.joints.ts = 100.1
    observed.end_effector_pose.position.x = positions[0]
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    clock[0] += 1.1
    observed.joints.ts = 100.2
    observed.end_effector_pose.position.x = positions[1]
    assert operation.advance(backend, stopped=False, feedback_max_age_s=0.5)
    assert operation.failed_id == "move"
    assert operation.completed_id is None
    assert operation.gripper_error == "Target not reached"
    backend.set_gripper_position.assert_not_called()
    backend.cancel.assert_called_once()
    assert not operation.advance(backend, stopped=False, feedback_max_age_s=0.5)


@pytest.fixture
def task_motion(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.monotonic", lambda: clock[0])
    monkeypatch.setattr("dimos.ar.manipulation.operation.time.time", lambda: clock[0])
    target = PoseStamped(frame_id="world")
    observed = SimpleNamespace(
        end_effector_pose=PoseStamped(frame_id="world", position=[.009, 0, 0]),
        joints=JointState(name=["joint"], position=[.032], ts=clock[0]),
    )
    backend = Mock(endpoint_status=(False, 0.0))
    state = SimpleNamespace(execution_status=SimpleNamespace(name="EXECUTING"), groups={"arm": observed})
    backend.get_state.return_value = state
    backend.cancel.return_value = SimpleNamespace(status=SimpleNamespace(name="COMPLETED"))
    operation = ManipulationOperation(plan={"duration": 1.0, "task_id": "apple"})
    operation.begin("move", "executing")
    operation.confirm_execution("arm", target, {"joint": 0.0}, now=clock[0])

    def advance(
        offset, *, holding=True, sample_at=None, feedback_at=None, stopped=False, status="EXECUTING",
        task_endpoint_samples=None,
    ):
        clock[0] = 100 + offset
        backend.endpoint_status = (holding, clock[0] if sample_at is None else sample_at)
        state.execution_status.name = status
        if observed.joints is not None:
            observed.joints.ts = clock[0] if feedback_at is None else feedback_at
        return operation.advance(
            backend, stopped=stopped, feedback_max_age_s=.5,
            task_endpoint_samples=task_endpoint_samples,
        )

    return operation, backend, advance


def test_task_motion_prefers_native_completion_while_holding(task_motion):
    operation, backend, advance = task_motion
    assert not advance(1.0)
    assert not advance(1.3)
    assert not advance(1.6)
    assert not advance(1.9)
    backend.cancel.assert_not_called()
    assert advance(2.0, holding=False, status="COMPLETED")
    assert operation.completed_id == "move"
    backend.cancel.assert_not_called()


def test_fresh_stationary_window_can_finish_before_near_pose_timer(task_motion):
    operation, backend, advance = task_motion

    def history(group, after):
        assert group == "arm"
        return [
            (
                JointState(name=["joint"], position=[.032], velocity=[.001], ts=after + i / 100),
                PoseStamped(frame_id="world", position=[.009, 0, 0]),
            )
            for i in range(1, 45)
        ]

    assert not advance(1.0, task_endpoint_samples=history)
    assert advance(1.46, task_endpoint_samples=history)
    assert operation.completed_id == "move"
    backend.cancel.assert_called_once()


@pytest.mark.parametrize(("case", "reason"), [
    ("stationary", None),
    ("offset_stationary", None),
    ("moving", "joint velocity too high"),
    ("gap", "feedback gap"),
    ("outside", "sample outside endpoint range"),
    ("missing", "joint feedback incomplete"),
    ("stale", "latest sample too old"),
    ("ownership", "task ownership unavailable"),
    ("malformed", "invalid measured history"),
    ("uncertain", "native receipt uncertain"),
])
def test_live_task_endpoint_can_reuse_contiguous_stationary_feedback(
    task_motion, case, reason, monkeypatch,
):
    logger = Mock()
    monkeypatch.setattr("dimos.ar.manipulation.operation.logger", logger)
    operation, backend, advance = task_motion
    if case == "offset_stationary":
        backend.get_state.return_value.groups["arm"].end_effector_pose.position.x = .018
    if case == "uncertain":
        backend.cancel.return_value.status.name = "UNCERTAIN"
    position_x = {"outside": .027, "offset_stationary": .018}.get(case, .009)

    def history(group, after):
        assert group == "arm"
        if case == "ownership":
            raise EndpointSamplesUnavailableError("task ownership unavailable")
        if case == "malformed":
            return [object()]
        return [
            (
                JointState(
                    name=["joint"], position=[.032], ts=after + i * .01,
                    velocity=[] if case == "missing" else [.05 if case == "moving" else .001],
                ),
                PoseStamped(position=[position_x, 0, 0]),
            )
            for i in range(1, 43 if case == "stale" else 50)
            if not (case == "gap" and 20 < i < 30)
        ]

    assert not advance(1.0, task_endpoint_samples=history)
    assert not advance(1.4, task_endpoint_samples=history)
    backend.cancel.assert_not_called()
    stationary = case in {"stationary", "offset_stationary"}
    assert advance(1.55, task_endpoint_samples=history) is stationary
    if stationary or case == "uncertain":
        backend.cancel.assert_called_once()
    else:
        backend.cancel.assert_not_called()
    assert (operation.completed_id == "move") is stationary
    if not stationary:
        backend.cancel.return_value.status.name = "COMPLETED"
        for offset in (1.9, 2.2):
            callback = history if case == "malformed" else None
            assert not advance(offset, task_endpoint_samples=callback)
        assert advance(2.5)
    assert logger.warning.call_args.kwargs["stationary_failure"] == reason


@pytest.mark.parametrize("status", ["COMPLETED", "ABORTED", "UNCERTAIN", "FAULT", "TIMED_OUT"])
def test_task_motion_bounded_fallback_requires_fresh_hold_and_confirmed_stop(task_motion, status):
    operation, backend, advance = task_motion
    backend.cancel.return_value.status.name = status
    for offset in (1.0, 1.4, 1.8, 2.2, 2.49):
        assert not advance(offset)
    backend.cancel.assert_not_called()
    assert advance(2.5) is (status in {"COMPLETED", "ABORTED"})
    backend.cancel.assert_called_once()
    assert (operation.completed_id == "move") is (status == "COMPLETED")
    assert (operation.failed_id == "move") is (status == "ABORTED")


@pytest.mark.parametrize("holding", [True, False])
def test_task_motion_stale_or_missing_hold_fails_only_at_bounded_deadline(task_motion, holding):
    operation, backend, advance = task_motion
    # Auxiliary refresh stalls on a previously true observation, or never
    # sees a hold at all. Either case must avoid a near-pose success.
    for offset in (1.0, 1.4, 1.8, 2.5, 4.4):
        assert not advance(offset, holding=holding, sample_at=101.0)
    backend.cancel.assert_not_called()
    assert advance(4.5, holding=holding, sample_at=101.0)
    assert operation.failed_id == "move"
    assert operation.gripper_error == "Trajectory completion timed out"
    backend.cancel.assert_called_once()


def test_task_motion_does_not_complete_or_cancel_again_while_stopped(task_motion):
    operation, backend, advance = task_motion
    assert not advance(1.0)
    assert not advance(1.4)
    assert not advance(1.8)
    assert not advance(2.2)
    assert not advance(2.5, stopped=True)
    assert not advance(4.5, stopped=True)
    assert operation.id == "move"
    backend.cancel.assert_not_called()


@pytest.mark.parametrize("feedback", ["stale", "missing", "outside", "duplicate", "no_target"])
def test_task_native_completion_with_unusable_feedback_retires_without_success(task_motion, feedback):
    operation, backend, advance = task_motion
    observed = backend.get_state.return_value.groups["arm"]
    feedback_at = {"stale": 101.0, "duplicate": 104.0}.get(feedback)
    if feedback == "missing":
        observed.joints = None
    elif feedback == "outside":
        observed.end_effector_pose.position.x = .04
    elif feedback == "no_target":
        operation.active.endpoint_pose = None
    operation.active.final_gripper = DeferredGripper("arm", 0.0, {"joint": 0.0})
    assert not advance(4.0, holding=False, feedback_at=feedback_at, status="COMPLETED")
    assert not advance(4.49, holding=False, feedback_at=feedback_at, status="COMPLETED")
    assert advance(4.5, holding=False, feedback_at=feedback_at, status="COMPLETED")
    assert operation.failed_id == "move"
    assert operation.gripper_error == "Endpoint feedback did not confirm arrival"
    backend.cancel.assert_not_called()
    backend.set_gripper_position.assert_not_called()


@pytest.mark.parametrize("status", ["IDLE", "NO_EXECUTION", "UNCERTAIN", "FAULT"])
def test_task_deadline_retires_confirmed_idle_without_resolving_uncertain_io(task_motion, status):
    operation, backend, advance = task_motion
    assert not advance(4.49, holding=False, status=status)
    confirmed = status in {"IDLE", "NO_EXECUTION"}
    assert advance(4.5, holding=False, status=status) is confirmed
    assert (operation.failed_id == "move") is confirmed
    assert operation.completed_id is None
    assert (operation.id == "move") is not confirmed
    backend.cancel.assert_not_called()


@pytest.mark.parametrize("status", ["EXECUTING", "COMPLETED"])
@pytest.mark.parametrize("drifting", [False, True])
def test_task_uses_short_endpoint_window_only_when_encoders_hold(task_motion, status, drifting):
    operation, backend, advance = task_motion

    def history(group, after):
        return [
            (
                JointState(
                    name=["joint"], position=[i * .00035 if drifting else .032],
                    velocity=[.035 if drifting else 0], ts=after + i * .01,
                ),
                PoseStamped(position=[.009, 0, 0]),
            )
            for i in range(1, 25)
        ]

    assert not advance(1.0, task_endpoint_samples=history)
    assert not advance(1.19, task_endpoint_samples=history)
    assert advance(
        1.25, holding=status == "EXECUTING", status=status, task_endpoint_samples=history,
    ) is (not drifting)
    assert (operation.completed_id == "move") is (not drifting)
    assert backend.cancel.call_count == int(not drifting and status == "EXECUTING")
