"""Historical collision generator; use verified authored assets for deployment.

Manufacturer CAD collision model with conservative full-stroke finger coverage.

Arm and housing use unchanged triangles. Each connected finger component is
covered by the convex hull of its closed/open vertices, a superset of its entire
linear sweep. Sweeps belong to the gripper body, not fictitious moving links.
This avoids overlapping per-link AABBs and requires no new self exclusions.
"""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import RobotModel
from openyam_coordinator_agentic.model_assets import verify_planning_assets
from openyam_coordinator_agentic.model_roles import PLANNING_JOINTS, safe_home

STROKE_M = 0.04695


def finger_position(opening: float) -> float:
    """Map calibrated hardware opening (0 closed, 1 open) to pinned URDF metres."""
    if not np.isfinite(opening) or not 0 <= opening <= 1:
        raise ValueError("Gripper opening must be finite and in [0, 1]")
    return -STROKE_M * opening


def origin_matrix(element: ET.Element | None) -> np.ndarray:
    matrix = np.eye(4)
    if element is not None:
        matrix[:3, :3] = Rotation.from_euler(
            "xyz", np.fromstring(element.get("rpy", "0 0 0"), sep=" ")
        ).as_matrix()
        matrix[:3, 3] = np.fromstring(element.get("xyz", "0 0 0"), sep=" ")
    return matrix


def build_collision_model(
    output: Path, provenance_path: Path, joint_zero_offsets_rad: dict[str, float] | None = None
) -> dict:
    """Refuse to regenerate authored geometry with the historical algorithm."""
    raise RuntimeError(
        "Historical generator omits the authored 20 mm distal extension. "
        "Use the checksum-protected workspace-config assets; regeneration requires "
        "a separately reviewed geometry migration."
    )


def model_config(
    path: Path,
    expected_joint_zero_offsets_rad: dict[str, float] | None = None,
    *,
    robot: str | None = None,
):
    """Build the fixed-jaw legacy policy without inheriting managed-model changes."""
    from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
    from dimos.manipulation.planning.spec.config import RobotModelConfig
    from dimos.robot.manipulators._modeling import named_for_robot

    manifest = verify_planning_assets(path)
    if (
        expected_joint_zero_offsets_rad is not None
        and manifest.get("joint_zero_offsets_rad", {}) != expected_joint_zero_offsets_rad
    ):
        raise ValueError("Collision model joint offsets do not match the workspace profile")
    config = RobotModelConfig(
        model=RobotModel.from_file(path).with_default_joint_acceleration_limit(2.0),
        joint_names=list(PLANNING_JOINTS),
        base_link="base",
        planning_groups=[
            PlanningGroupDefinition(
                name="manipulator",
                joint_names=PLANNING_JOINTS,
                base_link="base",
                tip_link="gripper_tip",
            )
        ],
        auto_convert_meshes=True,
        collision_exclusion_pairs=[],
        home_joints=list(safe_home(path, [0.0] * 6)),
    )
    return named_for_robot(config, robot)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--provenance", type=Path, required=True)
    parser.add_argument(
        "--joint-zero-offsets",
        type=Path,
        help="JSON mapping of measured arm joint offsets in radians",
    )
    args = parser.parse_args()
    offsets = json.loads(args.joint_zero_offsets.read_text()) if args.joint_zero_offsets else None
    if offsets is not None:
        offsets = offsets.get("joint_zero_offsets_rad", offsets)
    print(json.dumps(build_collision_model(args.output, args.provenance, offsets), indent=2))
