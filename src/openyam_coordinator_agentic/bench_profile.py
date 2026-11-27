"""Authoritative measured fiducial and camera inputs shared by AR and calibration."""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, field_validator

Vector = tuple[FiniteFloat, FiniteFloat, FiniteFloat]
Quaternion = tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat]


class BenchProfile(BaseModel):
    model_config = ConfigDict(extra="ignore")
    camera_serial: str = Field(min_length=1)
    camera_translation_m: Vector
    camera_quaternion_xyzw: Quaternion
    calibration_tag_family: Literal["36h11"] = "36h11"
    calibration_tag_id: int = Field(default=0, ge=0)
    calibration_tag_size_m: float = Field(default=0.056, gt=0)
    calibration_tag_center_from_arm_axis_m: Vector = (0, -0.120, 0)
    calibration_tag_quaternion_xyzw: Quaternion
    bench_top_z_m: FiniteFloat

    @field_validator("camera_quaternion_xyzw", "calibration_tag_quaternion_xyzw")
    @classmethod
    def unit_quaternion(cls, value: Quaternion) -> Quaternion:
        if abs(sum(v * v for v in value) - 1) > 1e-4:
            raise ValueError("Expected unit quaternion in xyzw order")
        return value

    def fiducial_mount(self) -> dict[str, object]:
        """Launcher-independent provider inputs; size is the black square edge."""
        return {
            "family": self.calibration_tag_family,
            "tag_id": self.calibration_tag_id,
            "size_m": self.calibration_tag_size_m,
            "translation_m": self.calibration_tag_center_from_arm_axis_m,
            "quaternion_xyzw": self.calibration_tag_quaternion_xyzw,
        }
