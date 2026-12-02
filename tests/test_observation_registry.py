"""Identity is stable while geometry is replaced, never accumulated."""

import threading
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest

from openyam_coordinator_agentic.observation_registry import ObservationRegistry


def detection(label, x, geometry=None):
    return (label, (x, 0.0, 0.1), 100.0, geometry)


@pytest.mark.parametrize("case", ["newer", "held", "other"])
def test_pickup_retry_reacquires_newer_same_object_observation(case):
    from openyam_coordinator_agentic.dense_scene_registration import (
        DenseObjectSceneRegistrationModule,
    )

    previous = SimpleNamespace(object_id="other" if case == "other" else "object", revision=4,
                               state="held" if case == "held" else "observed", label="cup")
    refreshed = SimpleNamespace(revision=5, center=(.1, 0, .1),
                                geometry=SimpleNamespace(size=SimpleNamespace(to_list=lambda: [.04, .05, .06])))
    registry = SimpleNamespace(revision=7, resolve=Mock(return_value=previous),
                               refresh_pickup=Mock(return_value=refreshed))
    transform = MagicMock()
    depth = SimpleNamespace(ts=123.)
    owner = SimpleNamespace(
        _scene_commit_lock=threading.RLock(), _scan_lock=threading.RLock(), registry=registry,
        _wait_for_pickup_frames=Mock(return_value=(SimpleNamespace(ts=123.), depth,
                                                   SimpleNamespace(frame_id="camera"))),
        tfbuffer=SimpleNamespace(get=Mock(return_value=transform)),
        config=SimpleNamespace(target_frame="world"), _detect_pickup_retry=Mock(return_value=[]),
        _lift_scan_candidates=Mock(return_value=[]),
    )
    result = DenseObjectSceneRegistrationModule.redetect_pickup_source(owner, "object", 3, None, 0.)
    if case != "newer":
        assert result is None
        registry.refresh_pickup.assert_not_called()
        return
    assert result == {"revision": 5, "center": (.1, 0, .1), "size": [.04, .05, .06]}
    assert registry.refresh_pickup.call_args.args[:2] == (previous, 7)


def test_observed_collision_bounds_include_separated_low_protrusion():
    import numpy as np

    from openyam_coordinator_agentic.dense_scene_registration import _observed_bounds

    rng = np.random.default_rng(42)
    surface = rng.uniform([.008, -.36, .005], [.078, -.29, .045], size=(1000, 3))
    protrusion = rng.uniform([.08, -.36, -.016], [.13, -.29, -.009], size=(100, 3))
    points = np.vstack([surface, protrusion])
    lower, upper = _observed_bounds(points)
    np.testing.assert_array_equal(lower, points.min(axis=0))
    np.testing.assert_array_equal(upper, points.max(axis=0))


def test_bounds_sensitivity_is_diagnostic_and_preserves_full_geometry():
    import numpy as np

    from openyam_coordinator_agentic.dense_scene_registration import (
        _bounds_center_sensitivity,
        _observed_bounds,
    )

    rng = np.random.default_rng(42)
    core = rng.uniform([0., 0., 0.], [.04, .04, .04], size=(1000, 3))
    points = np.vstack([core, [[.2, .02, .01]]])
    before = points.copy()
    assert _bounds_center_sensitivity(points) > .05
    lower, upper = _observed_bounds(points)
    np.testing.assert_array_equal(points, before)
    assert lower[0] == points[:, 0].min()
    assert upper[0] == .2


def test_observed_bounds_preserve_thin_and_continuous_geometry():
    import numpy as np

    from openyam_coordinator_agentic.dense_scene_registration import _observed_bounds

    rng = np.random.default_rng(7)
    for z_range in [(-.019, -.015), (-.018, .04)]:
        points = rng.uniform([-.05, -.34, z_range[0]], [.05, -.25, z_range[1]], size=(1000, 3))
        lower, upper = _observed_bounds(points)
        np.testing.assert_array_equal(lower, points.min(axis=0))
        np.testing.assert_array_equal(upper, points.max(axis=0))


def test_label_replacement_and_latest_geometry():
    registry = ObservationRegistry()
    first = registry.replace_labels(
        ["cup", "plate"], [detection("cup", 0, "old"), detection("plate", 1)]
    )[0]
    second = registry.replace_labels(["cup"], [detection("cup", 0.01, "new")])[0]
    assert first.object_id == second.object_id
    assert second.revision == 2
    assert second.geometry == "new"
    assert registry.resolve("plate")
    registry.replace_labels(["cup"], [])
    with pytest.raises(LookupError):
        registry.resolve("cup")


def test_held_disappearance_and_ambiguous_association():
    registry = ObservationRegistry()
    first = registry.replace_labels(["cup"], [detection("cup", 0), detection("cup", 0.08)])[0]
    before = registry.snapshot()
    with pytest.raises(ValueError, match="Ambiguous"):
        registry.replace_labels(["cup"], [detection("cup", 0.04)])
    assert registry.snapshot() == before
    registry.set_state(first.object_id, "held")
    registry.replace_labels(["cup"], [])
    assert registry.resolve(first.object_id).state == "held"


def test_two_detections_cannot_claim_one_identity():
    registry = ObservationRegistry()
    registry.replace_labels(["cup"], [detection("cup", 0)])
    before = registry.snapshot()
    with pytest.raises(ValueError):
        registry.replace_labels(["cup"], [detection("cup", 0.01), detection("cup", 0.02)])
    assert registry.snapshot() == before


def test_dropped_object_refresh_keeps_identity_and_rejects_ambiguity():
    registry = ObservationRegistry()
    first = registry.replace_labels(["apple"], [detection("apple", 0)])[0]
    registry.set_state(first.object_id, "held")
    held = registry.resolve(first.object_id)
    revision = registry.revision
    snapshot = object(), object(), object()
    moved = detection("apple", .152, SimpleNamespace())
    assert registry.refresh_pickup(held, revision - 1, [moved], snapshot) is None
    assert registry.refresh_pickup(
        held, revision, [moved, detection("apple", -.025)], snapshot,
    ) is None
    refreshed = registry.refresh_pickup(held, revision, [moved], snapshot)
    assert refreshed.object_id == first.object_id == moved[3].object_id
    assert refreshed.revision == first.revision + 1
    assert refreshed.center == moved[1]
    assert refreshed.scene_snapshot == snapshot
    assert refreshed.state == "observed"


def test_catalog_limit_and_release_retirement_are_atomic():
    registry = ObservationRegistry()
    with pytest.raises(ValueError, match="256"):
        registry.replace_labels(["cup"], [detection("cup", float(i)) for i in range(257)])
    assert registry.snapshot() == ()
    observation = registry.replace_labels(["cup"], [detection("cup", 0)])[0]
    registry.set_state(observation.object_id, "uncertain")
    registry.record_release(observation.object_id, (0.2, 0, .03), (.05, .06, .07), 2.0)
    assert registry.snapshot() == ()


def test_release_recovers_instance_on_a_unique_fresh_compatible_detection():
    from types import SimpleNamespace

    import numpy as np

    registry = ObservationRegistry()
    data = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array([.05, .06, .07])))
    source = registry.replace_labels(None, [("cup", (0, 0, .03), 1.0, data)])[0]
    registry.record_release(source.object_id, (.2, 0, .03), (.05, .06, .07), 2.0)
    assert registry.snapshot() == ()

    restored = registry.replace_labels(None, [("cup", (.21, 0, .03), 3.0, data)])[0]

    assert restored.object_id == source.object_id
    assert restored.revision == source.revision + 1
    assert restored.center == (.21, 0, .03)


def test_unique_release_association_accepts_changed_label_and_measured_size():
    import numpy as np

    registry = ObservationRegistry()
    initial = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array([.073, .075, .045])))
    source = registry.replace_labels(None, [("object", (0, 0, .03), 1., initial)])[0]
    registry.record_release(source.object_id, (.0407, -.326, .0268), (.073, .075, .045), 2.)
    enlarged = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array([.121, .077, .062])))
    restored = registry.replace_labels(None, [("other-label", (.0664, -.3257, .0138), 3., enlarged)])[0]
    assert restored.object_id == source.object_id
    assert restored.revision == source.revision + 1


def test_ambiguous_release_footprint_cannot_claim_either_observation():
    from types import SimpleNamespace

    import numpy as np

    registry = ObservationRegistry()
    data = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array([.05, .06, .07])))
    source = registry.replace_labels(None, [("cup", (0, 0, .03), 1.0, data)])[0]
    registry.record_release(source.object_id, (.2, 0, .03), (.05, .06, .07), 2.0)

    views = registry.replace_labels(None, [
        ("cup", (.18, 0, .03), 3.0, data), ("cup", (.23, 0, .03), 3.0, data),
    ])

    assert all(view.object_id != source.object_id for view in views)


def test_shared_detection_cannot_restore_either_plausible_release():
    from types import SimpleNamespace

    import numpy as np

    registry = ObservationRegistry()
    size = (.05, .06, .07)
    data = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array(size)))
    first, second = registry.replace_labels(None, [
        ("cup", (0, 0, .03), 1.0, data), ("cup", (.4, 0, .03), 1.0, data),
    ])
    registry.record_release(first.object_id, (.2, 0, .03), size, 2.0)
    registry.record_release(second.object_id, (.24, 0, .03), size, 2.0)
    # The first footprint matches both detections. The second matches only
    # the detection that is shared with the first footprint.
    views = registry.replace_labels(None, [
        ("cup", (.17, 0, .03), 3.0, data), ("cup", (.23, 0, .03), 3.0, data),
    ])
    assert {view.object_id for view in views}.isdisjoint({first.object_id, second.object_id})


def test_covered_empty_release_drops_identity_evidence():
    from types import SimpleNamespace

    import numpy as np

    registry = ObservationRegistry()
    data = SimpleNamespace(size=SimpleNamespace(to_numpy=lambda: np.array([.05, .06, .07])))
    source = registry.replace_labels(None, [("cup", (0, 0, .03), 1.0, data)])[0]
    registry.record_release(source.object_id, (.2, 0, .03), (.05, .06, .07), 2.0)
    registry.forget_release(source.object_id, before_ts=float("inf"))

    observed = registry.replace_labels(None, [("cup", (.2, 0, .03), 3.0, data)])[0]

    assert observed.object_id != source.object_id
