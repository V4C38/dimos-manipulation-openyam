import json
from pathlib import Path

from pydantic import ValidationError
import pytest

from openyam_coordinator_agentic.bench_profile import BenchProfile


def test_measured_fiducial_provider_uses_black_square_and_measured_rotation():
    raw = json.loads(
        (Path(__file__).parents[1] / "workspace-config/openyam_bench.json").read_text()
    )
    profile = BenchProfile.model_validate(raw)
    mount = profile.fiducial_mount()
    assert mount["family"] == "36h11"
    assert mount["tag_id"] == 0
    assert mount["size_m"] == 0.056
    assert mount["translation_m"] == (0, -0.120, 0)
    assert mount["quaternion_xyzw"] == tuple(raw["calibration_tag_quaternion_xyzw"])
    assert profile.bench_top_z_m == -0.020
    raw["calibration_tag_quaternion_xyzw"] = [0, 0, 0, 0]
    with pytest.raises(ValidationError):
        BenchProfile.model_validate(raw)
