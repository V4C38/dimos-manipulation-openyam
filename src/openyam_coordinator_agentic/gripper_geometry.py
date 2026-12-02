"""Collision geometry in TCP coordinates for grasp and insertion filtering."""

from copy import copy
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, cKDTree
import trimesh

from dimos.manipulation.grasp_verification import GraspVerificationConfig
from openyam_coordinator_agentic.collision_model import STROKE_M, origin_matrix

_SHELL_HEIGHT = np.linspace(-1, 1, 1900)
_SHELL_AZIMUTH = np.arange(len(_SHELL_HEIGHT)) * np.pi * (3 - np.sqrt(5))
_SHELL_RADIUS = np.sqrt(1 - _SHELL_HEIGHT**2)
_ELLIPSOID_SHELL = np.column_stack(
    (_SHELL_RADIUS * np.cos(_SHELL_AZIMUTH), _SHELL_RADIUS * np.sin(_SHELL_AZIMUTH), _SHELL_HEIGHT)
)


@dataclass(frozen=True)
class _PadPlanes:
    normals: np.ndarray
    offsets: np.ndarray
    rates: np.ndarray
    advance_end: int
    withdraw_end: int

    @classmethod
    def from_hull(cls, planes: np.ndarray, inward: int) -> "_PadPlanes":
        rates = inward * planes[:, 1]
        advance, withdraw = rates > 1e-8, rates < -1e-8
        order = np.concatenate((
            np.flatnonzero(advance), np.flatnonzero(withdraw), np.flatnonzero(~(advance | withdraw)),
        ))
        advance_end = int(advance.sum())
        withdraw_end = advance_end + int(withdraw.sum())
        return cls(
            np.ascontiguousarray(planes[order, :3]), planes[order, 3], rates[order[:withdraw_end]],
            advance_end, withdraw_end,
        )

    def contact_interval(
        self, points: np.ndarray, jaw_travel: float,
    ) -> tuple[np.ndarray, np.ndarray]:
        # Bounds of the feasible jaw travel are the intersection of every plane.
        # Grouping by travel direction retains the same constraints while
        # avoiding gathers of dense point-by-plane matrices for every candidate.
        errors = points @ self.normals.T
        errors += self.offsets
        errors[:, :self.withdraw_end] /= self.rates
        start = errors[:, :self.advance_end].max(axis=1, initial=0)
        end = errors[:, self.advance_end:self.withdraw_end].min(axis=1, initial=jaw_travel)
        return start, (start <= end) & np.all(errors[:, self.withdraw_end:] <= 0, axis=1)


class GripperGeometry:
    def __init__(
        self, model_path: Path, verification: GraspVerificationConfig | None = None,
    ) -> None:
        root = ET.parse(model_path).getroot()
        tip_joint = root.find("joint[@name='gripper_tip_joint']")
        gripper_link = root.find("link[@name='gripper']")
        if tip_joint is None or gripper_link is None:
            raise ValueError("OpenYAM gripper/TCP links are missing")
        self.gripper_from_tcp = origin_matrix(tip_joint.find("origin"))
        tcp_from_gripper = np.linalg.inv(self.gripper_from_tcp)

        def mesh_in_tcp(element: ET.Element) -> trimesh.Trimesh:
            mesh = element.find("geometry/mesh")
            path = Path(mesh.get("filename"))
            if not path.is_absolute():
                path = model_path.parent / path
            cad = trimesh.load(path, force="mesh")
            vertices = np.asarray(cad.vertices) * np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
            transform = tcp_from_gripper @ origin_matrix(element.find("origin"))
            cad.vertices = vertices @ transform[:3, :3].T + transform[:3, 3]
            return cad

        self._bounds: dict[str, tuple[np.ndarray, float, np.ndarray, np.ndarray]] = {}

        def convex_part(name: str, vertices: np.ndarray) -> tuple[str, np.ndarray, np.ndarray]:
            hull = ConvexHull(vertices)
            surface = vertices[hull.vertices]
            center = surface.mean(axis=0)
            self._bounds[name] = (
                center, float(np.linalg.norm(surface - center, axis=1).max()),
                surface.min(axis=0), surface.max(axis=0),
            )
            return name, surface, hull.equations

        # Manufacturer jaw meshes describe actual contact. The collision sweeps
        # deliberately extend farther during approach and retreat.
        self._physical_fingers: dict[str, np.ndarray] = {}
        self._stationary_parts: list[tuple[str, np.ndarray, np.ndarray]] = []
        for visual in gripper_link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            name = Path(mesh.get("filename")).stem
            if name in {"tip_left", "tip_right"}:
                cad = mesh_in_tcp(visual)
                self._physical_fingers[name] = np.asarray(cad.vertices)
                inward = STROKE_M if name == "tip_left" else -STROKE_M
                for index, component in enumerate(cad.split(only_watertight=False)):
                    opened = np.asarray(component.vertices)
                    # Convexity covers every intermediate displacement of the
                    # complete connected component, including early contact.
                    sweep = np.vstack((opened, opened + [0, inward, 0]))
                    self._stationary_parts.append(convex_part(f"{name}_physical_{index}", sweep))
        if self._physical_fingers.keys() != {"tip_left", "tip_right"}:
            raise ValueError("OpenYAM manufacturer finger meshes are missing")

        self.parts: list[tuple[str, np.ndarray, np.ndarray]] = []
        minimum_opening = (
            max(0.0, verification.open_position - verification.open_tolerance)
            if verification is not None and verification.enabled else 0.0
        )
        self._insertion_parts: list[tuple[str, np.ndarray, np.ndarray]] = []
        housing = False
        for collision in gripper_link.findall("collision"):
            name = collision.get("name", "")
            part = convex_part(name, np.asarray(mesh_in_tcp(collision).vertices))
            self.parts.append(part)
            # Authored jaw hulls cover open geometry plus a full inward stroke.
            # Remove only the part of that stroke the verified opening excludes.
            # Translating a convex hull by d adds n·d to its support along n.
            if name.startswith(("tip_left_sweep_", "tip_right_sweep_")):
                inward = STROKE_M if name.startswith("tip_left_") else -STROKE_M
                planes = part[2].copy()
                planes[:, 3] += minimum_opening * np.maximum(0, inward * planes[:, 1])
                self._insertion_parts.append((name, part[1], planes))
            else:
                self._insertion_parts.append(part)
            if name == "gripper_cad":
                housing = True
                self._stationary_parts.append(part)
        if not housing:
            raise ValueError("Gripper housing collision geometry is missing")
        # At contact the physical fingers can sweep their complete stroke.
        self._insertion_contact_parts = self._insertion_parts + [
            part for part in self._stationary_parts if part[0] != "gripper_cad"
        ]
        self.vertices = np.concatenate([part[1] for part in self.parts])
        self._stationary_vertices = np.concatenate([part[1] for part in self._stationary_parts])

    def with_unverified_opening(self) -> "GripperGeometry":
        """Share the CAD with advisory queries whose jaw aperture is unknown."""
        geometry = copy(self)
        geometry._insertion_parts = geometry.parts
        geometry._insertion_contact_parts = geometry.parts
        return geometry

    def validate_capture(self, gripper: dict, grasp_frame_to_tcp: list) -> None:
        grasp_from_gripper = np.asarray(grasp_frame_to_tcp) @ np.linalg.inv(self.gripper_from_tcp)
        grasp_from_tcp = np.asarray(grasp_frame_to_tcp)
        physical_depths = [
            float((vertices @ grasp_from_tcp[2, :3] + grasp_from_tcp[2, 3]).max())
            for vertices in self._physical_fingers.values()
        ]
        configured_depths = [
            float(gripper[f"offset_{aperture}"][2] + gripper[f"extents_{aperture}"][2] / 2)
            for aperture in ("open", "half_open")
        ]
        configured_depths.append(gripper["fingertip_depth"])
        if any(abs(physical - configured) > 0.001
               for physical in physical_depths for configured in configured_depths):
            raise ValueError("Capture depth/TCP transform disagree with physical fingertips")
        if not np.allclose(grasp_from_gripper[:3, 3], 0, atol=1e-6):
            raise ValueError("OpenYAM grasp frame must share the gripper body origin")
        if not np.allclose(
            grasp_from_gripper[:3, :3], [[0, 1, 0], [1, 0, 0], [0, 0, -1]], atol=1e-6
        ):
            raise ValueError("OpenYAM grasp closing/approach axes disagree with the gripper body")

    def _contains(
        self, name: str, planes: np.ndarray, points: np.ndarray, clearance: float
    ) -> bool:
        _, _, low, high = self._bounds[name]
        lower, upper = low - clearance, high + clearance
        x, y, z = points.T
        points = points[
            (x >= lower[0]) & (x <= upper[0])
            & (y >= lower[1]) & (y <= upper[1])
            & (z >= lower[2]) & (z <= upper[2])
        ]
        # A few separating planes reject most points in an elongated hull's
        # bounding box. Check those first, then verify every remaining plane.
        stride = max(1, len(planes) // 32)
        broad = planes[::stride]
        for start in range(0, len(points), 128):
            chunk = points[start : start + 128]
            distances = np.einsum("ij,kj->ik", chunk, broad[:, :3]) + broad[:, 3]
            chunk = chunk[np.all(distances <= clearance, axis=1)]
            # One point inside all planes is sufficient. Check one before
            # allocating the full point-by-plane distance matrix.
            if len(chunk):
                distances = np.einsum("j,kj->k", chunk[0], planes[:, :3]) + planes[:, 3]
                if np.all(distances <= clearance):
                    return True
            for offset in range(1, len(chunk), 32):
                distances = np.einsum(
                    "ij,kj->ik", chunk[offset : offset + 32], planes[:, :3]
                ) + planes[:, 3]
                if np.any(np.all(distances <= clearance, axis=1)):
                    return True
        return False

    def support_clearance(
        self, tcp_pose: np.ndarray, support_z: float, *, stationary_close: bool = False,
    ) -> float:
        """Vertical separation of the selected full-stroke cover from the bench."""
        vertices = self._stationary_vertices if stationary_close else self.vertices
        lowest = (vertices @ tcp_pose[2, :3]).min() + tcp_pose[2, 3]
        return float(lowest - support_z)

    @lru_cache(maxsize=4)
    def _finger_contact_hulls(
        self, approach_distance: float,
    ) -> tuple[tuple[int, np.ndarray, _PadPlanes, _PadPlanes, np.ndarray, np.ndarray], ...]:
        parts = []
        for name, vertices in self._physical_fingers.items():
            distal = vertices[vertices[:, 2] < 0]
            swept = np.vstack((vertices, vertices + [0, 0, approach_distance]))
            inward = 1 if name == "tip_left" else -1
            pad = ConvexHull(distal).equations
            parts.append((
                inward,
                ConvexHull(swept).equations,
                _PadPlanes.from_hull(pad[::max(1, len(pad) // 32)], inward),
                _PadPlanes.from_hull(pad, inward),
                distal.min(axis=0),
                distal.max(axis=0),
            ))
        return tuple(parts)

    def ellipsoid_finger_contact(
        self, tcp_pose: np.ndarray, center: np.ndarray, radii: np.ndarray,
        *, approach_distance: float, clearance: float, jaw_travel: float,
    ) -> tuple[float, tuple[float, float]] | None:
        """Certify open approach separation and estimate first contact at both distal pads."""
        axes, position = tcp_pose[:3, :3], tcp_pose[:3, 3]
        local_center = (center - position) @ axes
        local_radii = radii[:, None] * axes
        parts = self._finger_contact_hulls(approach_distance)
        radii_key = local_radii.dtype.str, local_radii.tobytes()
        support = self._ellipsoid_support(approach_distance, *radii_key)
        separation = []
        for (_, swept, _, _, _, _), supported in zip(parts, support, strict=True):
            normals = swept[:, :3]
            # A separating hull face proves clearance for the whole linear
            # open-finger approach, including all points of the fitted shell.
            separation.append(float(np.max(normals @ local_center + swept[:, 3] - supported)))
        margin = min(separation)
        if margin < clearance:
            return None

        shell = self._ellipsoid_shell(*radii_key) + local_center
        contacts = []
        for inward, _, broad, pad, minimum, maximum in parts:
            low, high = minimum.copy(), maximum.copy()
            if inward > 0:
                high[1] += jaw_travel
            else:
                low[1] -= jaw_travel
            points = shell[np.all((shell >= low) & (shell <= high), axis=1)]
            if not len(points):
                return None
            # A subset of hull planes can only remove impossible contacts.
            # The complete hull still determines the actual travel.
            _, possible = broad.contact_interval(points, jaw_travel)
            if not np.any(possible):
                return None
            start, touches = pad.contact_interval(points[possible], jaw_travel)
            if not np.any(touches):
                return None
            contacts.append(float(start[touches].min()))
        return margin, (contacts[0], contacts[1])

    @lru_cache(maxsize=64)
    def _ellipsoid_support(
        self, approach_distance: float, dtype: str, radii: bytes,
    ) -> tuple[np.ndarray, ...]:
        """Reuse shell support for candidates that differ only by translation."""
        local_radii = np.frombuffer(radii, dtype=dtype).reshape(3, 3)
        return tuple(
            np.linalg.norm(swept[:, :3] @ local_radii.T, axis=1)
            for _, swept, _, _, _, _ in self._finger_contact_hulls(approach_distance)
        )

    @staticmethod
    @lru_cache(maxsize=64)
    def _ellipsoid_shell(dtype: str, radii: bytes) -> np.ndarray:
        local_radii = np.frombuffer(radii, dtype=dtype).reshape(3, 3)
        return _ELLIPSOID_SHELL @ local_radii

    def obstruction(
        self,
        tcp_pose: np.ndarray,
        scene: np.ndarray,
        scene_tree: cKDTree | None,
        object_points: np.ndarray,
        *,
        support_z: float,
        clearance: float,
        approach_distance: float,
        step: float = 0.005,
        stationary_close: bool = False,
        sample_checks: dict[float, str | None] | None = None,
    ) -> str | None:
        """Check the approach, with an optional memo for identical pose and scene inputs."""
        if stationary_close and approach_distance != 0:
            raise ValueError("Stationary jaw clearance requires zero approach distance")
        rotation = tcp_pose[:3, :3]
        # A half-space covers the support plane under the object even where
        # object exclusion removed its depth pixels.
        if self.support_clearance(tcp_pose, support_z, stationary_close=stationary_close) < clearance:
            return "support_plane_collision"
        for distance in np.linspace(
            0, approach_distance, int(np.ceil(approach_distance / step)) + 1
        ):
            if sample_checks is not None and distance in sample_checks:
                reason = sample_checks[distance]
            else:
                if stationary_close:
                    parts = self._stationary_parts
                elif approach_distance == 0:
                    parts = self.parts
                else:
                    parts = self._insertion_parts if distance else self._insertion_contact_parts
                position = tcp_pose[:3, 3] + rotation[:, 2] * distance
                reason = self._obstruction_at_position(
                    position, rotation, parts, scene, scene_tree, object_points, clearance,
                )
                if sample_checks is not None:
                    sample_checks[distance] = reason
            if reason is not None:
                return reason
        return None

    def _obstruction_at_position(
        self, position: np.ndarray, rotation: np.ndarray,
        parts: list[tuple[str, np.ndarray, np.ndarray]], scene: np.ndarray,
        scene_tree: cKDTree | None, object_points: np.ndarray, clearance: float,
    ) -> str | None:
        for name, _, planes in parts:
            center, radius, _, _ = self._bounds[name]
            if scene_tree is not None:
                indices = scene_tree.query_ball_point(position + rotation @ center, radius + clearance)
                if indices:
                    local = (scene[indices] - position) @ rotation
                    if self._contains(name, planes, local, clearance):
                        return "scene_insertion_collision"
            # Only the palm can forbid contact with the grasped object.
            if name == "gripper_cad":
                local = (object_points - position) @ rotation
                if self._contains(name, planes, local, clearance):
                    return "palm_object_collision"
        return None
