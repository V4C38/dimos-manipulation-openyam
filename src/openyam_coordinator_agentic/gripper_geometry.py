"""Collision geometry in TCP coordinates for grasp and insertion filtering."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull, cKDTree
import trimesh

from openyam_coordinator_agentic.collision_model import origin_matrix


class GripperGeometry:
    def __init__(self, model_path: Path) -> None:
        root = ET.parse(model_path).getroot()
        tip_joint = root.find("joint[@name='gripper_tip_joint']")
        gripper_link = root.find("link[@name='gripper']")
        if tip_joint is None or gripper_link is None:
            raise ValueError("OpenYAM gripper/TCP links are missing")
        self.gripper_from_tcp = origin_matrix(tip_joint.find("origin"))
        tcp_from_gripper = np.linalg.inv(self.gripper_from_tcp)

        def mesh_vertices(element: ET.Element) -> np.ndarray:
            mesh = element.find("geometry/mesh")
            path = Path(mesh.get("filename"))
            if not path.is_absolute():
                path = model_path.parent / path
            vertices = np.asarray(trimesh.load(path, force="mesh").vertices)
            vertices = vertices * np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
            transform = tcp_from_gripper @ origin_matrix(element.find("origin"))
            return vertices @ transform[:3, :3].T + transform[:3, 3]

        # Manufacturer jaw meshes describe actual contact. The collision sweeps
        # deliberately extend farther and are used only for clearance.
        self._physical_fingers: dict[str, np.ndarray] = {}
        for visual in gripper_link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            name = Path(mesh.get("filename")).stem
            if name in {"tip_left", "tip_right"}:
                self._physical_fingers[name] = mesh_vertices(visual)
        if self._physical_fingers.keys() != {"tip_left", "tip_right"}:
            raise ValueError("OpenYAM manufacturer finger meshes are missing")

        self.parts: list[tuple[str, np.ndarray, np.ndarray]] = []
        self._bounds: dict[str, tuple[np.ndarray, float, np.ndarray, np.ndarray]] = {}
        for collision in gripper_link.findall("collision"):
            vertices = mesh_vertices(collision)
            hull = ConvexHull(vertices)
            name = collision.get("name", "")
            vertices = vertices[hull.vertices]
            center = vertices.mean(axis=0)
            self._bounds[name] = (
                center,
                float(np.linalg.norm(vertices - center, axis=1).max()),
                vertices.min(axis=0),
                vertices.max(axis=0),
            )
            self.parts.append((name, vertices, hull.equations))
        if not self.parts:
            raise ValueError("Gripper collision geometry is missing")
        self.vertices = np.concatenate([part[1] for part in self.parts])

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
        points = points[np.all((points >= low - clearance) & (points <= high + clearance), axis=1)]
        # A few separating planes reject most points in an elongated hull's
        # bounding box. Check those first, then verify every remaining plane.
        stride = max(1, len(planes) // 32)
        broad = planes[::stride]
        for start in range(0, len(points), 128):
            chunk = points[start : start + 128]
            distances = np.einsum("ij,kj->ik", chunk, broad[:, :3]) + broad[:, 3]
            chunk = chunk[np.all(distances <= clearance, axis=1)]
            if not len(chunk):
                continue
            distances = np.einsum(
                "ij,kj->ik", chunk, planes[:, :3]
            ) + planes[:, 3]
            if np.any(np.all(distances <= clearance, axis=1)):
                return True
        return False

    def support_clearance(self, tcp_pose: np.ndarray, support_z: float) -> float:
        """Vertical separation of the lowest conservative sweep from the bench."""
        lowest = (self.vertices @ tcp_pose[2, :3]).min() + tcp_pose[2, 3]
        return float(lowest - support_z)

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
    ) -> str | None:
        rotation = tcp_pose[:3, :3]
        # A half-space covers the support plane under the object even where
        # object exclusion removed its depth pixels.
        if self.support_clearance(tcp_pose, support_z) < clearance:
            return "support_plane_collision"
        for distance in np.linspace(
            0, approach_distance, int(np.ceil(approach_distance / step)) + 1
        ):
            position = tcp_pose[:3, 3] + rotation[:, 2] * distance
            for name, _, planes in self.parts:
                center, radius, _, _ = self._bounds[name]
                if scene_tree is not None:
                    indices = scene_tree.query_ball_point(
                        position + rotation @ center, radius + clearance
                    )
                    if indices:
                        local = (scene[indices] - position) @ rotation
                        if self._contains(name, planes, local, clearance):
                            return "scene_insertion_collision"
                # Sweeps cover closed as well as open fingers and cannot be
                # used to forbid intended finger/object contact. The palm can.
                if name == "gripper_cad":
                    local = (object_points - position) @ rotation
                    if self._contains(name, planes, local, clearance):
                        return "palm_object_collision"
        return None
