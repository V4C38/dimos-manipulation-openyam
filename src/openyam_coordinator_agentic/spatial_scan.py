"""Publish workbench observations to AR without owning manipulation hardware."""

from __future__ import annotations

from typing import Any, Protocol

from dimos.agents.annotation import skill
from dimos.agents.skill_result import SkillResult
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.spec.utils import Spec
from openyam_coordinator_agentic.outcomes import WorkflowOutcome


class ObservedSceneSpec(Spec, Protocol):
    def scan(self, names: list[str]) -> list[dict[str, Any]]: ...
    def scan_workbench(
        self, issued_at: float | None = None, label: str | None = None,
    ) -> list[dict[str, Any]]: ...
    def get_versioned_spatial_scene(self) -> tuple[
        list[dict[str, Any]], list[dict[str, Any]], int, int | None
    ]: ...
    def clear_workbench_observations(self) -> None: ...
    def get_live_workbench_depth(self, after_ts: float) -> dict[str, Any] | None: ...
    def get_workbench_camera_view(self) -> dict[str, Any] | None: ...


class SpatialScenePresenterSpec(Spec, Protocol):
    def ar_publish_spatial_scene(
        self, objects: list[dict[str, Any]], cloud: list[dict[str, Any]] | None = None,
        catalog_revision: int | None = None, clear_revision: int | None = None,
    ) -> None: ...
    def ar_publish_workbench_camera_view(self, view: dict[str, Any]) -> None: ...


class ReleasedSceneReconciliationSpec(Spec, Protocol):
    def ar_reconcile_released_scene(self) -> None: ...


class SpatialScanModule(Module):
    _observed_scene: ObservedSceneSpec
    _scene_presenter: SpatialScenePresenterSpec
    _released_scene: ReleasedSceneReconciliationSpec

    @rpc
    def ar_publish_observed_scene(self) -> None:
        objects, points, revision, cleared = self._observed_scene.get_versioned_spatial_scene()
        self._scene_presenter.ar_publish_spatial_scene(objects, points, revision, cleared)

    def _scan(
        self, names: list[str] | None = None, *, issued_at: float | None = None,
        label: str | None = None,
    ) -> list[dict[str, Any]]:
        if names:
            objects = self._observed_scene.scan(names)
        elif label is None:
            objects = self._observed_scene.scan_workbench(issued_at)
        else:
            objects = self._observed_scene.scan_workbench(issued_at, label)
        self._released_scene.ar_reconcile_released_scene()
        self.ar_publish_observed_scene()
        camera_view = self._observed_scene.get_workbench_camera_view()
        if camera_view is not None:
            self._scene_presenter.ar_publish_workbench_camera_view(camera_view)
        return objects

    @rpc
    def ar_scan_workbench(
        self, issued_at: float | None = None, label: str | None = None,
    ) -> dict[str, int]:
        return {
            item["object_id"]: item["revision"]
            for item in self._scan(issued_at=issued_at, label=label)
        }

    @rpc
    def ar_clear_workbench(self) -> None:
        self._observed_scene.clear_workbench_observations()
        self.ar_publish_observed_scene()

    @rpc
    def ar_live_workbench_depth(self, after_ts: float) -> dict[str, Any] | None:
        return self._observed_scene.get_live_workbench_depth(after_ts)

    @skill
    def scan_manipulation_scene(self, names: list[str] | None = None) -> SkillResult:
        """Scan the workbench for objects, with optional names to focus detection."""
        try:
            objects = self._scan(names)
        except (LookupError, RuntimeError, ValueError) as exc:
            return WorkflowOutcome.fail("PERCEPTION_FAILED", str(exc)).to_skill_result()
        return SkillResult(
            message="Observed a fresh manipulation snapshot", metadata={"objects": objects}
        )
