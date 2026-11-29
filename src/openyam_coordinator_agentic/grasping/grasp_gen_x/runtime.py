"""Loaded only inside the GraspGenX environment; preserve upstream pose validation."""

from __future__ import annotations

from contextvars import ContextVar
from typing import TYPE_CHECKING

from graspgenx_runtime.runtime import GraspGenXRuntimeModule
import numpy as np

from dimos.core.core import rpc
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.utils.logging_config import setup_logger
from openyam_coordinator_agentic.grasping.grasp_gen_x.module import (
    ConfiguredGraspGenXConfig,
    ConfiguredGraspGenXModule,
)

logger = setup_logger()
_sample_limit: ContextVar[int | None] = ContextVar("openyam_grasp_sample_limit", default=None)

if TYPE_CHECKING:
    from graspgenx_runtime.backend import GraspGenXRuntime


class ConfiguredInference:
    def __init__(self, runtime: GraspGenXRuntime, config: ConfiguredGraspGenXConfig) -> None:
        self._sampler = runtime._sampler
        self.config = config

    def infer(self, points: np.ndarray, num_samples: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        from graspgenx.grasp_server import GraspGenXSampler

        # Keep every generated proposal until scene/orientation/contact gates.
        configured = self.config.num_samples if num_samples is None else num_samples
        poses, scores = GraspGenXSampler.run_inference(
            points,
            self._sampler,
            num_grasps=min(configured, _sample_limit.get() or configured),
            grasp_threshold=self.config.min_raw_score,
            topk_num_grasps=-1,
            min_grasps=1,
            max_tries=1,
            remove_outliers=self.config.remove_outliers,
        )
        return poses.detach().cpu().numpy(), scores.detach().cpu().numpy()


class ConfiguredGraspGenXRuntimeModule(GraspGenXRuntimeModule, ConfiguredGraspGenXModule):
    config: ConfiguredGraspGenXConfig

    @rpc
    def start(self) -> None:
        PointCloud2.lcm_warmup()
        super().start()
        if not isinstance(self._runtime, ConfiguredInference):
            self._runtime = ConfiguredInference(self._runtime, self.config)
            logger.info(
                "OpenYAM GraspGenX configured",
                num_samples=self.config.num_samples,
                min_raw_score=self.config.min_raw_score,
                remove_outliers=self.config.remove_outliers,
                max_candidates=self.config.max_candidates,
                gripper=self.config.gripper.model_dump(),
            )

    @rpc
    def propose_grasps(self, object_pointcloud: PointCloud2) -> GraspCandidateArray:
        return super().propose_grasps(object_pointcloud)

    @rpc
    def propose_grasps_budgeted(
        self, object_pointcloud: PointCloud2, sample_limit: int,
    ) -> GraspCandidateArray:
        if type(sample_limit) is not int or not 40 <= sample_limit <= self.config.num_samples:
            raise ValueError("Grasp proposal sample limit is out of range")
        token = _sample_limit.set(sample_limit)
        try:
            return self.propose_grasps(object_pointcloud)
        finally:
            _sample_limit.reset(token)
