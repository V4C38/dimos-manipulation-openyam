"""The contact gate must reject rapid motion even at the requested TCP pose."""

from types import SimpleNamespace

import pytest

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic import pick_and_place_module as pick_module


class Clock:
    def __init__(self) -> None:
        self.now = 100.0

    def time(self) -> float:
        return self.now

    def monotonic(self) -> float:
        return self.now

    def sleep(self, duration: float) -> None:
        self.now += duration


class MeasuredArm:
    def __init__(self, samples: list[tuple[JointState, PoseStamped]], clock: Clock) -> None:
        self.samples = samples
        self.clock = clock
        self.cancelled = False
        self.reported = False
        self.reply_delays: list[float] = []

    def measured_group_samples(
        self, group: str, after_ts: float
    ) -> list[tuple[JointState, PoseStamped]]:
        assert group == "manipulator"
        result = [
            observation
            for observation in self.samples
            if after_ts < observation[0].ts <= self.clock.now
        ]
        if self.reply_delays:
            self.clock.sleep(self.reply_delays.pop(0))
        return result

    def cancel(self) -> None:
        self.cancelled = True

    def report_tracking_failure(self, reason: str) -> None:
        self.reported = True


def _settle(
    monkeypatch, positions: list[float], reply_delays: list[float] | None = None
) -> tuple[object, MeasuredArm]:
    clock = Clock()
    monkeypatch.setattr(pick_module, "time", clock)
    target = PoseStamped(frame_id="world")
    samples = [
        (
            JointState(
                ts=100.0 + index * 0.01,
                name=["joint"],
                position=[position],
                velocity=[0.0],
                effort=[0.0],
            ),
            target,
        )
        for index, position in enumerate(positions, start=1)
    ]
    arm = MeasuredArm(samples, clock)
    arm.reply_delays = reply_delays or []
    config = SimpleNamespace(
        contact_position_tolerance_m=0.005,
        contact_orientation_tolerance_deg=3.0,
        settle_timeout_s=0.25,
        max_joint_state_age_s=0.5,
        max_feedback_gap_s=0.05,
        max_stationary_step_rad=0.004,
        max_stationary_velocity_rad_s=0.04,
        stationary_interval_s=0.1,
    )
    module = SimpleNamespace(config=config, _manipulation=arm)
    failure = pick_module.OpenYamPickAndPlaceModule._await_pose(module, target, "manipulator")
    return failure, arm


def test_continuous_stationary_feedback_allows_contact(monkeypatch) -> None:
    failure, arm = _settle(monkeypatch, [0.0] * 30)
    assert failure is None
    assert not arm.cancelled


def test_rapid_joint_steps_keep_jaws_open(monkeypatch) -> None:
    failure, arm = _settle(monkeypatch, [0.0, 0.042] * 15)
    assert failure is not None
    assert arm.cancelled
    assert arm.reported


def test_delayed_reply_preserves_contiguous_stationary_feedback(monkeypatch) -> None:
    failure, arm = _settle(monkeypatch, [0.0] * 30, [0, 0.06])
    assert failure is None
    assert not arm.cancelled


@pytest.mark.parametrize(("mode", "success"), [
    ("fresh", True), ("brief_gap", True), ("cached", False), ("released", False),
    ("invalid_baseline", False),
])
def test_lift_requires_distinct_held_jaw_measurements(monkeypatch, mode, success):
    clock = Clock()
    monkeypatch.setattr(pick_module, "time", clock)
    started = clock.now

    def feedback(_group):
        if mode == "brief_gap" and clock.now == started:
            return None
        return (started if mode == "cached" else clock.now), (.002 if mode == "released" else .61)

    module = SimpleNamespace(
        config=SimpleNamespace(
            grasp_verification=SimpleNamespace(held_low=.1, held_high=.95),
            hold_verification_s=.4, max_joint_state_age_s=.5, max_hold_aperture_change=.05,
        ),
        _hold_feedback=feedback,
    )
    baseline = float("nan") if mode == "invalid_baseline" else .61
    result = pick_module.OpenYamPickAndPlaceModule._verify_lift(module, "manipulator", baseline)
    assert (result is None) is success
    if result is not None:
        assert result.error_code == "HOLD_VERIFICATION_FAILED"


@pytest.mark.parametrize(("target", "first", "stopped", "mode", "settled"), [
    (0.0, .95, .002, "before_dispatch", False),
    (0.0, .95, .002, "cached_after", False),
    (1.0, .002, .95, "cached_after", False),
    (0.0, .95, .61, "fresh", True),
    (1.0, .002, .95, "fresh", True),
])
def test_gripper_settle_requires_distinct_post_dispatch_acquisitions(
    monkeypatch, target, first, stopped, mode, settled,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig
    from openyam_coordinator_agentic import task_workflow

    clock = Clock()
    monkeypatch.setattr(task_workflow, "time", clock)
    config = GraspVerificationConfig(timeout=.4)
    began = clock.now
    dispatched = []

    def command(target, group):
        dispatched.append((target, group))
        # The reply can arrive after the jaw moved. The cutoff must still
        # exclude a sample cached during the command.
        clock.sleep(.04)
        return SimpleNamespace(succeeded=True)

    def read(_group):
        if mode == "before_dispatch":
            return began + .03, stopped
        if mode == "cached_after":
            return began + .08, stopped
        return clock.now, stopped

    engine = SimpleNamespace(
        config=SimpleNamespace(grasp_verification=config, max_joint_state_age_s=.5),
        _manipulation=SimpleNamespace(set_gripper_position=command),
        _hold_feedback=read,
    )
    result = task_workflow.TaskBoundPickAndPlaceModule._settle_acquired_gripper(
        engine, target, "manipulator", config.open_tolerance if target == 1.0 else None,
        (began, first),
    )
    assert dispatched == [(target, "manipulator")]
    assert result.settled is settled
    if settled:
        assert result.moved
        assert result.position == stopped
    if mode == "before_dispatch":
        assert result.position is None
