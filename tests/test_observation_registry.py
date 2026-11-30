"""Identity is stable while geometry is replaced, never accumulated."""

from types import SimpleNamespace

import pytest

from openyam_coordinator_agentic.observation_registry import ObservationRegistry


def detection(label, x, geometry=None):
    return (label, (x, 0.0, 0.1), 100.0, geometry)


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
    registry.discard(observation.object_id)
    assert registry.snapshot() == ()
