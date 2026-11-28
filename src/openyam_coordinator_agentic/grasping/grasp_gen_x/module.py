"""Configurable GraspGenX facade using a repository-owned isolated project."""

import os
from pathlib import Path

from pydantic import Field, model_validator

from dimos.manipulation.grasping.grasp_gen_x.module import GraspGenXConfig, GraspGenXModule
from dimos.protocol.service.spec import BaseConfig
from dimos.utils.data import get_project_root
import openyam_coordinator_agentic


class GraspGenXSamplingConfig(BaseConfig):
    num_samples: int = Field(default=400, ge=40, le=2000)
    min_raw_score: float = Field(default=0.7, ge=0, le=1)
    remove_outliers: bool = False


class ConfiguredGraspGenXConfig(GraspGenXConfig, GraspGenXSamplingConfig):
    """Upstream gripper contract plus configurable proposal sampling."""

    @model_validator(mode="after")
    def _retain_sample_capacity(self):
        self.max_candidates = max(self.max_candidates, self.num_samples)
        return self


class ConfiguredGraspGenXModule(GraspGenXModule):
    config: ConfiguredGraspGenXConfig
    project_dir = str(Path(__file__).resolve().parent / "project")
    implementation = (
        "openyam_coordinator_agentic.grasping.grasp_gen_x.runtime:ConfiguredGraspGenXRuntimeModule"
    )

    def _runtime_env(self) -> dict[str, str]:
        env = super()._runtime_env()
        env.setdefault("DIMOS_ALLOW_MISSING_COCKPIT", "1")
        package_parent = Path(openyam_coordinator_agentic.__file__).resolve().parent.parent
        # Reuse the pinned upstream implementation as a read-only dependency.
        paths = [str(package_parent), str(get_project_root() / "native/python/graspgenx")]
        if env.get("PYTHONPATH"):
            paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(paths)
        return env
