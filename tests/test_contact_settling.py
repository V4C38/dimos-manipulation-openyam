"""The contact gate must reject rapid motion even at the requested TCP pose."""

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from openyam_coordinator_agentic import pick_and_place_module as pick_module
from openyam_coordinator_agentic.grasp_quality import GraspQualityConfig, GraspQualityFilter
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry
from openyam_coordinator_agentic.outcomes import WorkflowOutcome


@pytest.mark.parametrize("mode", ["corrected", "unsupported", "planning_failed", "retired", "changed", "changed_after"])
def test_capture_correction_rechecks_geometry_motion_and_feedback(mode):
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(support_plane_z_m=-.02, transit_position_tolerance_m=.025,
                                    contact_orientation_tolerance_deg=5.)
    attained = PoseStamped(frame_id="world", position=[0, 0, .01])
    requested = PoseStamped(frame_id="world", position=[0, 0, 0])
    pregrasp = PoseStamped(frame_id="world", position=[0, 0, .04])
    engine._last_grasp_leg = (pregrasp, attained, "arm")
    cloud = SimpleNamespace(ts=1., frame_id="world")
    failure = WorkflowOutcome.fail("CONTACT_NOT_SUPPORTED", "Insufficient capture")
    changed = WorkflowOutcome.fail("STALE_OBSERVATION", "Changed")
    engine._before_pick_effect = Mock(return_value=changed if mode == "changed" else None)
    engine._observation_failure = Mock(return_value=None)
    engine._task_current = lambda: mode != "retired"
    engine._grasp_quality = SimpleNamespace(filter=Mock(return_value=(
        SimpleNamespace(candidates=[] if mode == "unsupported" else [object()]), {},
    )))
    engine._servo = Mock(return_value=(WorkflowOutcome.fail("PLANNING_FAILED", "Blocked")
                                      if mode == "planning_failed" else None))
    engine._validate_attained_contact = Mock(return_value=(
        (None, changed) if mode == "changed_after" else (requested, None)
    ))
    engine._fresh_group_pose = Mock(return_value=requested)

    reached, result, target = engine._correct_capture_contact(
        "object", attained, requested, pregrasp, "arm", cloud, object(), raw_score=.8,
        historical_fallback=False, original_failure=failure,
    )

    if mode == "corrected":
        assert reached is requested and result is None and target is requested
        engine._servo.assert_called_once()
        assert engine._validate_attained_contact.call_args.kwargs["stage"] == "corrected_preclose"
    elif mode == "changed_after":
        assert result is changed and target is requested
        assert engine._servo.call_count == 2
        assert engine._servo.call_args.args[:2] == (requested, pregrasp)
        assert engine._last_grasp_leg is None
    else:
        assert target is None
        if mode == "retired":
            assert result.error_code == "CANCELLED"
        else:
            assert result is (changed if mode == "changed" else failure)
        engine._validate_attained_contact.assert_not_called()
        if mode == "changed":
            engine._servo.assert_called_once_with(attained, pregrasp, "arm", position_tolerance_m=.025)
            assert engine._last_grasp_leg is None
        elif mode != "planning_failed":
            engine._servo.assert_not_called()


def test_apple_correction_rechecks_measured_contact_after_one_motion():
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(support_plane_z_m=-.02)
    correction = np.eye(4)
    correction[1, 3] = .009
    engine._grasp_quality = SimpleNamespace(
        shell_contact_corrections=Mock(return_value=[correction, correction]),
    )
    engine._before_pick_effect = Mock(return_value=None)
    engine._observation_failure = Mock(return_value=None)
    engine._servo = Mock(return_value=None)
    actual = PoseStamped(frame_id="world")
    unstable = WorkflowOutcome.fail("CONTACT_NOT_SUPPORTED", "Grip not secure")
    engine._validate_attained_contact = Mock(return_value=(actual, unstable))
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    cloud, scene = object(), object()

    result = engine._correct_shell_contact(
        "apple", actual, actual, actual, "arm", cloud, scene, shell, raw_score=.8,
        historical_fallback=True, original_failure=unstable,
    )

    assert result == (actual, unstable, engine._servo.call_args.args[1])
    engine._servo.assert_called_once()
    assert engine._servo.call_args.args[1].y == pytest.approx(.009)
    engine._validate_attained_contact.assert_called_once()
    assert engine._validate_attained_contact.call_args.kwargs["stage"] == "corrected_preclose"


def test_apple_correction_cannot_move_a_replaced_observation():
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(support_plane_z_m=-.02)
    engine._grasp_quality = SimpleNamespace(
        shell_contact_corrections=Mock(return_value=[np.eye(4)]),
    )
    replaced = WorkflowOutcome.fail("CANCELLED", "Object observation changed")
    engine._before_pick_effect = Mock(return_value=replaced)
    engine._observation_failure = Mock(return_value=None)
    engine._task_current = lambda: False
    engine._servo = Mock()
    actual = PoseStamped(frame_id="world")

    assert engine._correct_shell_contact(
        "apple", actual, actual, actual, "arm", object(), object(),
        (np.zeros(3), np.ones(3), .004, np.zeros(2)), raw_score=.8,
        historical_fallback=True, original_failure=replaced,
    ) == (actual, replaced, None)
    engine._servo.assert_not_called()


@pytest.mark.parametrize("when", ["before", "after"])
def test_shell_correction_retreats_from_changed_observation(when):
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(support_plane_z_m=-.02, transit_position_tolerance_m=.025)
    engine._grasp_quality = SimpleNamespace(shell_contact_corrections=Mock(return_value=[np.eye(4)]))
    changed = WorkflowOutcome.fail("STALE_OBSERVATION", "Object observation changed")
    engine._before_pick_effect = Mock(return_value=changed if when == "before" else None)
    engine._observation_failure = Mock(return_value=None)
    engine._task_current = lambda: True
    engine._servo = Mock(return_value=None)
    actual = PoseStamped(frame_id="world")
    pregrasp = PoseStamped(frame_id="world", position=[0, 0, .04])
    engine._last_grasp_leg = (pregrasp, actual, "arm")
    engine._fresh_group_pose = Mock(return_value=actual)
    engine._validate_attained_contact = Mock(return_value=(None, changed))
    _, failure, _ = engine._correct_shell_contact(
        "object", actual, actual, pregrasp, "arm", object(), object(),
        (np.zeros(3), np.ones(3), .004, np.zeros(2)), raw_score=.8,
        historical_fallback=True, original_failure=None,
    )
    assert failure is changed
    assert engine._servo.call_count == (1 if when == "before" else 2)
    assert engine._servo.call_args.args[:2] == (actual, pregrasp)
    assert engine._last_grasp_leg is None


def test_optional_apple_correction_keeps_verified_contact_if_planner_rejects_move():
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(support_plane_z_m=-.02)
    engine._grasp_quality = SimpleNamespace(
        shell_contact_corrections=Mock(return_value=[np.eye(4)]),
    )
    engine._before_pick_effect = Mock(return_value=None)
    engine._observation_failure = Mock(return_value=None)
    engine._servo = Mock(return_value=WorkflowOutcome.fail("PLANNING_FAILED", "Obstructed"))
    engine._validate_attained_contact = Mock()
    actual = PoseStamped(frame_id="world")

    assert engine._correct_shell_contact(
        "apple", actual, actual, actual, "arm", object(), object(),
        (np.zeros(3), np.ones(3), .004, np.zeros(2)), raw_score=.8,
        historical_fallback=True, original_failure=None,
    ) == (actual, None, None)
    engine._servo.assert_called_once()
    engine._validate_attained_contact.assert_not_called()


@pytest.mark.parametrize(("clear", "depth", "balance", "recoverable"), [
    (True, .043, .013, True),
    (True, .047, .013, False),
    (True, .043, .015, False),
    (True, .043, None, False),
    (False, .043, .013, False),
])
def test_off_center_contact_requires_clear_geometry_and_bilateral_bite(
    clear, depth, balance, recoverable,
):
    pose = PoseStamped(frame_id="world")
    quality = SimpleNamespace(
        filter=Mock(side_effect=lambda batch, *_args, **_kwargs: (
            batch if clear else SimpleNamespace(candidates=[]), {},
        )),
        shell_bite=lambda *_: (False, depth, balance),
    )
    engine = SimpleNamespace(
        config=SimpleNamespace(contact_orientation_tolerance_deg=3., support_plane_z_m=-.02),
        _observation_failure=lambda _: None, _fresh_group_pose=lambda _: pose,
        _grasp_quality=quality, _last_grasp_quality={},
    )
    cloud = SimpleNamespace(ts=100., frame_id="world")
    _, failure = pick_module.OpenYamPickAndPlaceModule._validate_attained_contact(
        engine, pose, "manipulator", cloud, cloud, .75,
        stage="preclose", round_shell=(np.zeros(3), np.ones(3), .004, np.zeros(2)),
    )

    assert failure is not None
    assert ("shell_recoverable_imbalance_m" in failure.metadata) is recoverable
    assert quality.filter.call_args.kwargs["stationary_close"] is True


def test_one_sided_apple_fit_failure_requests_correction_without_authorizing_close():
    pose = PoseStamped(frame_id="world")
    corrected = np.eye(4)
    corrected[1, 3] = .005
    report = {
        "rejected": {"object_does_not_fit": 1},
        "closing_fit": {
            "bounds_m": [-.0143, .0485], "half_aperture_m": .04395,
            "recoverable_shift_m": .00455,
        },
    }
    rejected = SimpleNamespace(candidates=[])
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(
        contact_orientation_tolerance_deg=3., support_plane_z_m=-.02,
    )
    engine._observation_failure = Mock(return_value=None)
    engine._before_pick_effect = Mock(return_value=None)
    engine._fresh_group_pose = Mock(return_value=pose)
    engine._last_grasp_quality = {}
    engine._servo = Mock(return_value=None)
    quality = SimpleNamespace(
        filter=Mock(return_value=(rejected, report)),
        shell_contact_corrections=Mock(return_value=[corrected]),
    )
    engine._grasp_quality = quality
    cloud = SimpleNamespace(ts=100., frame_id="world")
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))

    _, unrecognized = engine._validate_attained_contact(pose, "arm", cloud, cloud, .75)
    assert unrecognized is not None
    assert "shell_contact_correction" not in unrecognized.metadata

    attained, failure = engine._validate_attained_contact(
        pose, "arm", cloud, cloud, .75, stage="preclose", round_shell=shell,
    )
    assert attained is pose and failure is not None
    assert failure.error_code == "CONTACT_NOT_SUPPORTED"
    assert failure.metadata["shell_contact_correction"] is True
    assert failure.metadata["shell_closing_fit_shift_m"] == pytest.approx(.00455)
    assert "shell_recoverable_imbalance_m" not in failure.metadata

    _, rechecked, correction_target = engine._correct_shell_contact(
        "apple", attained, pose, pose, "arm", cloud, cloud, shell,
        raw_score=.75, historical_fallback=True, original_failure=failure,
    )
    assert rechecked is not None and rechecked.error_code == "CONTACT_NOT_SUPPORTED"
    assert correction_target is engine._servo.call_args.args[1]
    assert quality.shell_contact_corrections.call_args.kwargs["closing_fit_shift_m"] == .00455
    engine._servo.assert_called_once()
    assert quality.filter.call_count == 3
    assert quality.filter.call_args.kwargs["stationary_close"] is True


@pytest.mark.parametrize("pad_difference_m", [.01432, None])
def test_measured_apple_fit_inside_physical_opening_can_close_when_both_pads_reach(
    pad_difference_m,
):
    measured = PoseStamped(frame_id="world", position=[.0092, 0, 0])
    report = {
        "rejected": {},
        "closing_fit": {
            "bounds_m": [-.017, .0461], "half_aperture_m": .04395,
            "physical_half_aperture_m": .04695, "fits_physical_aperture": True,
        },
    }
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(
        contact_orientation_tolerance_deg=3., support_plane_z_m=-.02,
    )
    engine._observation_failure = Mock(return_value=None)
    engine._fresh_group_pose = Mock(return_value=measured)
    engine._last_grasp_quality = {}
    engine._grasp_quality = SimpleNamespace(
        filter=Mock(side_effect=lambda batch, *_a, **_k: (batch, report)),
        shell_bite=Mock(return_value=(False, .042, pad_difference_m)),
    )
    cloud = SimpleNamespace(ts=100., frame_id="world")
    shell = (np.zeros(3), np.ones(3), .004, np.zeros(2))
    reached, failure = engine._validate_attained_contact(
        PoseStamped(frame_id="world"), "arm", cloud, cloud, .75, stage="preclose",
        round_shell=shell,
    )
    assert reached is measured
    assert (failure is None) == (pad_difference_m is not None)
    assert bool(report.get("shell_contact_correction_preferred")) == (pad_difference_m is not None)
    assert engine._grasp_quality.filter.call_args.kwargs["stationary_close"]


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
    monkeypatch, positions: list[float], reply_delays: list[float] | None = None,
    *, elapsed: float = 0.0, motion_started: float | None = None,
    position_error_m: float = 0.0, position_tolerance_m: float | None = None,
    velocity: float = 0.0,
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
                velocity=[velocity],
                effort=[0.0],
            ),
            PoseStamped(frame_id="world", position=[position_error_m, 0.0, 0.0]),
        )
        for index, position in enumerate(positions, start=1)
    ]
    arm = MeasuredArm(samples, clock)
    arm.reply_delays = reply_delays or []
    config = SimpleNamespace(
        contact_position_tolerance_m=pick_module.GraspExecutionConfig().contact_position_tolerance_m,
        contact_orientation_tolerance_deg=3.0,
        settle_timeout_s=0.25,
        max_joint_state_age_s=0.5,
        max_feedback_gap_s=0.05,
        max_stationary_step_rad=0.004,
        max_stationary_velocity_rad_s=0.04,
        stationary_interval_s=0.1,
    )
    module = SimpleNamespace(config=config, _manipulation=arm)
    clock.sleep(elapsed)
    failure = pick_module.OpenYamPickAndPlaceModule._await_pose(
        module, target, "manipulator", motion_started=motion_started,
        position_tolerance_m=position_tolerance_m,
    )
    return failure, arm


@pytest.mark.parametrize(("position_error_m", "transit", "settled"), [
    (0.025, True, True),
    (0.026, True, False),
    (0.025, False, True),
    (0.026, False, False),
])
def test_measured_arrival_accepts_stationary_tracking_error(
    monkeypatch, position_error_m, transit, settled,
):
    config = pick_module.GraspExecutionConfig()
    failure, arm = _settle(
        monkeypatch, [0.0] * 30, position_error_m=position_error_m,
        position_tolerance_m=config.transit_position_tolerance_m if transit else None,
    )
    assert (failure is None) is settled
    assert arm.cancelled is not settled


def test_completed_motion_reuses_its_fresh_stationary_feedback(monkeypatch):
    failure, arm = _settle(monkeypatch, [0.0] * 20, elapsed=.20, motion_started=100.)
    assert failure is None
    assert arm.clock.now == pytest.approx(100.20)


def test_feedback_before_motion_cannot_certify_its_endpoint(monkeypatch):
    failure, arm = _settle(monkeypatch, [0.0] * 20, elapsed=.20, motion_started=100.18)
    assert failure is not None
    assert not arm.cancelled
    assert arm.reported


def test_completed_motion_reports_a_stationary_miss_before_full_timeout(monkeypatch):
    failure, arm = _settle(
        monkeypatch, [0.0] * 30, motion_started=100.0,
        position_error_m=.016, position_tolerance_m=.01125,
    )
    assert failure is not None and failure.message.startswith("Arm missed target")
    assert failure.metadata["stationary_arrival_miss"] is True
    assert arm.clock.now < 100.20
    assert not arm.cancelled


@pytest.mark.parametrize(("positions", "velocity", "settled"), [
    ([0.0] * 30, 0.0415140415, True),
    ([0.0007 * index for index in range(30)], 0.0415140415, False),
    ([0.0] * 30, 0.10, True),
])
def test_completed_motion_requires_encoder_agreement_at_borderline_velocity(
    monkeypatch, positions, velocity, settled,
):
    failure, arm = _settle(
        monkeypatch, positions, motion_started=100.0, velocity=velocity,
        position_error_m=0.006,
    )
    assert (failure is None) is settled
    assert not arm.cancelled
    assert arm.reported is not settled


@pytest.mark.parametrize(("error", "velocity", "age", "settled"), [
    (0.0223163195, 0.021978022, 0.0661301613, True),
    (0.041, 0.0, 0.0, False),
    (0.0223163195, 0.05, 0.0, True),
    (0.0223163195, 0.0, 0.6, False),
])
def test_home_recovery_accepts_supported_pose_with_fresh_stationary_feedback(
    monkeypatch, error, velocity, age, settled,
):
    clock = Clock()
    monkeypatch.setattr(pick_module, "time", clock)
    target = JointState(name=["joint"], position=[0.0])

    def get_state():
        joints = JointState(
            ts=clock.time() - age, name=["joint"], position=[error], velocity=[velocity],
        )
        return SimpleNamespace(groups={"manipulator": SimpleNamespace(joints=joints)})

    arm = MeasuredArm([], clock)
    module = SimpleNamespace(
        config=pick_module.GraspExecutionConfig(settle_timeout_s=0.5),
        _manipulation=SimpleNamespace(get_state=get_state, cancel=arm.cancel),
    )
    failure = pick_module.OpenYamPickAndPlaceModule._await_home(module, target, "manipulator")
    assert (failure is None) is settled
    assert arm.cancelled is not settled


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


@pytest.mark.parametrize("shallow", [False, True])
def test_preclose_apple_checks_measured_bite_even_with_clear_scene(monkeypatch, shallow):
    center = np.array([-.0213124, -.347268, .014879])
    radii = np.array([.042595, .0407759, .034879])
    orientation = Rotation.from_euler("ZX", [75, 10], degrees=True)
    target = PoseStamped(
        frame_id="world",
        position=(center + orientation.as_matrix()[:, 2] * .038).tolist(),
        orientation=orientation.as_quat().tolist(),
    )
    reached = target
    if shallow:
        target = PoseStamped(
            frame_id="world",
            position=[-.02956238, -.32846755, .06274595],
            orientation=[-.10165771, .00509096, .62742377, .77199689],
        )
        reached = PoseStamped(
            frame_id="world",
            position=[-.03282148, -.33479879, .06817677],
            orientation=[-.11170136, .01776167, .62587921, .77167515],
        )
    workspace = Path(__file__).resolve().parents[1] / "docs/workspace"
    quality = GraspQualityFilter(
        {"extents_open": [.0939, .03, .07], "offset_open": [0, 0, .1]},
        np.eye(4).tolist(), GraspQualityConfig(), GripperGeometry(workspace / "yam_collision.urdf"),
    )
    monkeypatch.setattr(quality, "filter", lambda batch, *_args, **_kwargs: (batch, {}))
    module = SimpleNamespace(
        config=SimpleNamespace(
            contact_orientation_tolerance_deg=3.0,
            support_plane_z_m=-.02,
        ),
        _observation_failure=lambda _cloud: None,
        _fresh_group_pose=lambda _group: reached,
        _grasp_quality=quality,
        _last_grasp_quality={},
    )
    cloud = SimpleNamespace(ts=100.0, frame_id="world")
    measured, failure = pick_module.OpenYamPickAndPlaceModule._validate_attained_contact(
        module, target, "manipulator", cloud, cloud, .75,
        stage="preclose", round_shell=(center, radii, .004, np.zeros(2)),
    )
    assert measured is reached
    if shallow:
        assert failure is not None
        assert failure.error_code == "CONTACT_NOT_SUPPORTED"
    else:
        assert failure is None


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


@pytest.mark.parametrize(("tail", "expected_polls", "success"), [
    pytest.param((.5875765073577286, .62, .62, .62, .62), 11, True, id="recovered"),
    pytest.param((.5875765073577286, .58, .62, .62, .62), 7, False, id="persistent"),
    pytest.param((.62, .62, .62, .5875765073577286, .62), 11, False, id="late"),
    pytest.param((.0011720276077614952, .62, .62, .62, .62), 6, False, id="empty-jaws"),
])
def test_lift_requalifies_one_obstructed_excursion(monkeypatch, tail, expected_polls, success):
    clock = Clock()
    monkeypatch.setattr(pick_module, "time", clock)
    baseline = .6394061726787343
    readings = iter((baseline,) * 5 + tail + (.62,))
    polls = 0

    def feedback(_group):
        nonlocal polls
        polls += 1
        return clock.now, next(readings)

    module = SimpleNamespace(
        config=SimpleNamespace(
            grasp_verification=SimpleNamespace(held_low=.1, held_high=.95),
            hold_verification_s=1., max_joint_state_age_s=.5, max_hold_aperture_change=.05,
        ),
        _hold_feedback=feedback,
    )
    result = pick_module.OpenYamPickAndPlaceModule._verify_lift(module, "manipulator", baseline)
    assert (result is None) is success
    assert polls == expected_polls
    if result is not None:
        assert result.error_code == "HOLD_VERIFICATION_FAILED"


@pytest.mark.parametrize(("mode", "expected_error"), [
    ("covered", None),
    ("short_lift", None),
    ("gap", None),
    ("no_history", None),
    ("no_arrival_sample", "HOLD_VERIFICATION_FAILED"),
    ("loss_in_motion", "HOLD_VERIFICATION_FAILED"),
    ("loss_at_arrival", "HOLD_VERIFICATION_FAILED"),
    ("retired", "CANCELLED"),
])
def test_lift_hold_reuses_history_only_with_endpoint_confirmation(monkeypatch, mode, expected_error):
    clock = Clock()
    monkeypatch.setattr(pick_module, "time", clock)
    endpoint = clock.now
    before_lift = endpoint - (0.75 if mode == "short_lift" else 2)
    baseline = .61
    # The last recorded sample precedes the measured endpoint. Fresh
    # confirmation at the achieved pose must come from the live feedback.
    history = [(endpoint - .05 - .1 * index, baseline) for index in reversed(range(19))]
    if mode == "gap":
        history = [sample for sample in history if not endpoint - .6 < sample[0] < endpoint - .3]
    elif mode == "short_lift":
        history = [sample for sample in history if sample[0] > before_lift]
    elif mode == "no_history":
        history = []
    elif mode == "loss_in_motion":
        history[0] = (history[0][0], .002)

    def feedback(_group):
        if mode == "no_arrival_sample":
            return history[-1]
        return clock.now, .002 if mode == "loss_at_arrival" else baseline

    def jaw_history(group, since):
        assert group == "manipulator"
        assert since == before_lift
        return history

    current = iter([True, mode != "retired"])
    module = SimpleNamespace(
        config=SimpleNamespace(
            grasp_verification=SimpleNamespace(held_low=.1, held_high=.95),
            hold_verification_s=1., max_joint_state_age_s=.5, max_hold_aperture_change=.05,
        ),
        _hold_feedback=feedback,
        _lift_jaw_history=jaw_history,
        _task_current=lambda: next(current, True),
    )
    result = pick_module.OpenYamPickAndPlaceModule._verify_lift(
        module, "manipulator", baseline, lift_started=before_lift, attained_at=endpoint,
    )
    assert (result.error_code if result is not None else None) == expected_error
    if mode == "short_lift":
        assert clock.now - endpoint == pytest.approx(.4)
    elif mode in {"no_history", "no_arrival_sample"}:
        assert clock.now - endpoint >= 1
    elif mode == "gap":
        assert .7 <= clock.now - endpoint <= 1.
    else:
        assert clock.now == endpoint


@pytest.mark.parametrize(("target", "first", "stopped", "mode", "settled"), [
    (0.0, .95, .002, "before_dispatch", False),
    (0.0, .95, .002, "cached_after", False),
    (1.0, .002, .95, "cached_after", False),
    (0.0, .95, .61, "fresh", True),
    (1.0, .002, .95, "fresh", True),
    (0.0, .63, .63, "obstructed_reference", True),
    (0.0, .63, .63, "fresh", False),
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
        (began, first), settled_reference=first if mode == "obstructed_reference" else None,
    )
    assert dispatched == [(target, "manipulator")]
    assert result.settled is settled
    if settled:
        assert result.moved == (first != stopped)
        assert result.position == stopped
    if mode == "before_dispatch":
        assert result.position is None


@pytest.mark.parametrize(("intermediate", "reading", "expected_polls"), [
    (True, .55, 1),    # Reached the contact waypoint from above.
    (True, .62, 3),    # Stationary pad obstruction before the waypoint.
    (False, .55, 3),   # Final clamp still requires distinct settled samples.
])
def test_closing_waypoint_waits_for_stability_only_when_needed(
    monkeypatch, intermediate, reading, expected_polls,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig
    from openyam_coordinator_agentic import task_workflow

    clock = Clock()
    monkeypatch.setattr(task_workflow, "time", clock)
    config = GraspVerificationConfig()
    samples = []

    def read(_group):
        samples.append(clock.now)
        return clock.now, reading

    engine = SimpleNamespace(
        config=SimpleNamespace(grasp_verification=config, max_joint_state_age_s=.5),
        _manipulation=SimpleNamespace(set_gripper_position=lambda *_: SimpleNamespace(succeeded=True)),
        _hold_feedback=read,
    )
    result = task_workflow.TaskBoundPickAndPlaceModule._settle_acquired_gripper(
        engine, .55, "arm", .015, (clock.now, .80), continue_on_arrival=intermediate,
    )
    assert result.settled and result.moved
    # The first acquisition shares the dispatch timestamp and cannot count.
    assert len(samples) == 1 + expected_polls
    assert result.elapsed == pytest.approx(config.poll_interval * expected_polls)


@pytest.mark.parametrize(("mode", "targets"), [
    ("normal", [.55, 0.]),
    ("unobstructed_contact_stage", [.55, 0.]),
    ("early_obstruction", [.55, 0.]),
    ("contact_obstruction", [.55, 0.]),
    ("stale", [.55]),
    ("retired", [.55]),
])
def test_measured_closure_stages_keep_attachment_uncertain_until_final_clamp(
    monkeypatch, mode, targets,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig, GripperSettle
    from openyam_coordinator_agentic import task_workflow
    from openyam_coordinator_agentic.manipulation_intent import AcceptedIntent

    clock = Clock()
    monkeypatch.setattr(task_workflow, "time", clock)
    identity = np.eye(4)
    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(
        grasp_verification=GraspVerificationConfig(), max_joint_state_age_s=.5,
    )
    engine._accepted_intent = AcceptedIntent(
        "task", 1, "actor", "arm", "control", "object", 1, 2, "map", "odom",
        identity, identity, (.08, .08, .07), label="apple",
    )
    engine._grasp_quality = SimpleNamespace(contact_opening_fraction=lambda _report: .65)
    engine._last_grasp_quality = {}
    events = []
    engine._task_presentation = SimpleNamespace(
        ar_record_held_object=lambda _, held: events.append(("context", held.state)),
    )
    engine._manipulation = SimpleNamespace(get_state=lambda: SimpleNamespace(groups={
        "arm": SimpleNamespace(end_effector_pose=PoseStamped(frame_id="world")),
    }))
    sent = []
    reading = 1.

    def settle(
        target, _group, _tolerance, baseline, *, settled_reference=None, continue_on_arrival=False,
    ):
        nonlocal reading
        assert engine._held_context.state == "uncertain"
        assert baseline[1] == reading
        assert settled_reference == (
            {"normal": .63, "early_obstruction": .88, "contact_obstruction": .74}.get(mode)
            if target == 0. else None
        )
        assert continue_on_arrival == (target == .55)
        reading = {
            .55: {"early_obstruction": .88, "contact_obstruction": .74,
                  "unobstructed_contact_stage": .55}.get(mode, .63),
            0.: 0. if mode == "unobstructed_contact_stage" else .63,
        }[target]
        sent.append(target)
        events.append(("effect", target))
        clock.sleep(.1)
        return GripperSettle(True, reading, True, .1)

    engine._settle_acquired_gripper = settle
    engine._hold_feedback = lambda _: (clock.now - int(mode == "stale" and bool(sent)), reading)
    engine._task_current = lambda: not (mode == "retired" and bool(sent))
    if mode == "retired":
        with pytest.raises(RuntimeError, match="retired"):
            engine._command_and_settle(0., "arm")
    else:
        result = engine._command_and_settle(0., "arm")
        assert result.settled == (mode in {
            "normal", "unobstructed_contact_stage", "early_obstruction", "contact_obstruction",
        })
        if mode == "normal":
            assert result.position == .63
            assert result.elapsed == pytest.approx(.2)
    assert events[0] == ("context", "uncertain")
    assert sent == targets


@pytest.mark.parametrize("contact_readback,contact_fraction,expect_clamp", [
    (.5701457574, .5183025393, True),
    (.5756116606, .5175750862, True),
    (.60, .5183025393, True),
    (.5774336283, .4692308267, True),
    (.96, .4692308267, False),
])
def test_measured_closure_allows_step_tolerance_at_obstructed_upper_edge(
    contact_readback, contact_fraction, expect_clamp,
):
    from dimos.manipulation.grasp_verification import GraspVerificationConfig, GripperSettle
    from openyam_coordinator_agentic import task_workflow

    engine = object.__new__(task_workflow.TaskBoundPickAndPlaceModule)
    engine.config = SimpleNamespace(grasp_verification=GraspVerificationConfig(), max_joint_state_age_s=1.)
    engine._task_current = lambda: True
    clock = __import__("time")
    engine._hold_feedback = lambda _: (clock.time(), contact_readback)
    engine._settle_acquired_gripper = Mock(side_effect=[
        GripperSettle(True, contact_readback, True, .3),
        GripperSettle(True, contact_readback, True, .4),
    ])
    result = engine._settle_measured_closure("arm", None, (clock.time(), 1.), contact_fraction)
    assert result.settled is expect_clamp
    assert engine._settle_acquired_gripper.call_count == (2 if expect_clamp else 1)
    if expect_clamp:
        assert engine._settle_acquired_gripper.call_args.kwargs["settled_reference"] == contact_readback


@pytest.mark.parametrize("outcomes, jaw, attained_xyz, expected_calls, expected_error", [
    (("miss", "miss", "success"), .62, (0, 0, .029), 3, None),
    (("miss", "miss", "miss"), .62, (0, 0, .029), 3, "EXECUTION_FAILED"),
    # First measured lift endpoints from physical attempts 01 and 08.
    (("miss",), .62, (-.000080, -.000596, .032987), 1, None),
    (("miss",), .62, (.001632, -.000574, .031689), 1, None),
    (("miss",), .62, (.0157, 0, .043), 1, None),
    (("miss", "miss", "miss"), .62, (.027, 0, .043), 3, "EXECUTION_FAILED"),
    (("miss",), .01, (.0157, 0, .043), 1, "HOLD_VERIFICATION_FAILED"),
    (("unknown",), .62, (0, 0, .029), 1, "EXECUTION_FAILED"),
])
def test_loaded_lift_retries_same_target_from_attained_pose(
    monkeypatch, outcomes, jaw, attained_xyz, expected_calls, expected_error,
):
    engine = object.__new__(pick_module.OpenYamPickAndPlaceModule)
    engine.config = SimpleNamespace(
        max_joint_state_age_s=.3, max_hold_aperture_change=.05,
        transit_position_tolerance_m=.025, contact_orientation_tolerance_deg=8.,
        grasp_verification=SimpleNamespace(held_low=.1, held_high=.9),
    )
    engine._manipulation = SimpleNamespace(effect_uncertain=False)
    monkeypatch.setattr(pick_module.time, "time", lambda: 10.)
    engine._hold_feedback = Mock(return_value=(9.9, jaw))
    attained = PoseStamped(frame_id="world", position=attained_xyz)
    engine._fresh_group_pose = Mock(return_value=attained)
    miss = WorkflowOutcome.fail("EXECUTION_FAILED", "Arm missed target by 16.0 mm, 1.7°")
    miss.metadata["stationary_arrival_miss"] = True
    statuses = {
        "miss": miss, "success": None,
        "unknown": WorkflowOutcome.fail("EXECUTION_FAILED", "Arm feedback unavailable"),
    }
    engine._servo = Mock(side_effect=[statuses[outcome] for outcome in outcomes])
    source = PoseStamped(frame_id="world")
    target = PoseStamped(frame_id="world", position=(0, 0, .045))
    result = engine._execute_loaded_lift(source, target, "manipulator", .62)
    assert (result.error_code if result else None) == expected_error
    assert engine._servo.call_count == expected_calls
    for i, call in enumerate(engine._servo.call_args_list):
        assert call.args == (source if i == 0 else attained, target, "manipulator")
        assert call.kwargs == {"position_tolerance_m": .015}
