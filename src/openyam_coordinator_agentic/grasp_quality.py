"""Contact support, insertion clearance, and directional ranking for OpenYAM."""

from __future__ import annotations

from itertools import product
from typing import Any

import numpy as np
from pydantic import Field
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.manipulation_msgs.GraspCandidate import GraspCandidate
from dimos.msgs.manipulation_msgs.GraspCandidateArray import GraspCandidateArray
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Header import Header
from dimos.protocol.service.spec import BaseConfig
from openyam_coordinator_agentic.gripper_geometry import GripperGeometry

_HISTORICAL_TOP_MAX_TILT_DEG = 45.0
_HISTORICAL_SIDE_MIN_TILT_DEG = 60.0
_HISTORICAL_SIDE_SCORE_SCALE = 0.5
SHELL_PREFERRED_BITE_DEPTH_M = 0.040
SHELL_MAX_BITE_DEPTH_M = 0.046
MAX_CONTACT_CORRECTION_M = 0.014
RoundShell = tuple[np.ndarray, np.ndarray, float, np.ndarray]


class GraspQualityConfig(BaseConfig):
    """Serializable contact and clearance thresholds shared by all grasp variants."""

    model_config = {"frozen": True, "allow_inf_nan": False}

    min_object_points: int = Field(default=150, gt=0)
    voxel_size_m: float = Field(default=0.003, gt=0)
    min_occupied_voxels: int = Field(default=24, gt=0)
    min_capture_points: int = Field(default=50, gt=0)
    min_closing_span_m: float = Field(default=0.006, gt=0)
    max_tilt_deg: float = Field(default=60.0, gt=0, lt=90)
    tilt_score_floor: float = Field(default=0.5, gt=0, le=1)
    min_raw_score: float = Field(default=0.7, gt=0, le=1)
    min_capture_fraction: float = Field(default=0.25, gt=0, le=1)
    min_contact_points_per_side: int = Field(default=12, gt=0)
    min_contact_normal_alignment: float = Field(default=0.25, gt=0, le=1)
    jaw_margin_m: float = Field(default=0.003, gt=0)
    clearance_m: float = Field(default=0.003, gt=0)
    preferred_support_clearance_m: float = Field(default=0.012, gt=0)
    preferred_capture_margin_m: float = Field(default=0.006, ge=0)
    diversity_distance_m: float = Field(default=0.01, gt=0)
    diversity_angle_deg: float = Field(default=15.0, gt=0)
    max_candidates: int = Field(default=100, gt=0)
    tracking_error_samples: tuple[
        tuple[tuple[float, float, float], tuple[float, float, float]], ...
    ] = Field(default=(), max_length=5)


def pose_matrix(candidate: GraspCandidate | Pose) -> np.ndarray:
    pose = candidate.pose if isinstance(candidate, GraspCandidate) else candidate
    matrix = np.eye(4)
    matrix[:3, :3] = pose.orientation.to_rotation_matrix()
    matrix[:3, 3] = pose.position.to_list()
    return matrix


def similar_grasp(a: np.ndarray, b: np.ndarray, distance: float, angle_deg: float) -> bool:
    if np.linalg.norm(a[:3, 3] - b[:3, 3]) >= distance:
        return False
    # Parallel jaws are equivalent after a half-turn around their approach axis.
    relative = a[:3, :3].T @ b[:3, :3]
    angles = [
        np.degrees(np.arccos(np.clip((np.trace(relative @ symmetry) - 1) / 2, -1, 1)))
        for symmetry in (np.eye(3), np.diag([-1, -1, 1]))
    ]
    return min(angles) < angle_deg


def _closing_span_bounds(values: np.ndarray) -> tuple[float, float]:
    """Compute the two linear quantiles in a private, nonempty slab sample."""
    last = len(values) - 1
    lo_rank, hi_rank = 0.02 * last, 0.98 * last
    lo, hi = int(lo_rank), int(hi_rank)
    lo_next, hi_next = min(lo + 1, last), min(hi + 1, last)
    values.partition((lo, lo_next, hi, hi_next))

    def interpolate(rank: float, lower: int, upper: int) -> float:
        weight = rank - lower
        first, second = values[lower], values[upper]
        delta = second - first
        # Match NumPy's linear interpolation from the closer endpoint.
        if weight >= 0.5:
            return float(second - delta * (1 - weight))
        return float(first + delta * weight)

    return interpolate(lo_rank, lo, lo_next), interpolate(hi_rank, hi, hi_next)


def round_object_center(cloud: PointCloud2, support_z: float) -> np.ndarray | None:
    """Estimate the hidden side of a round object resting on the known bench plane."""
    points = cloud.points_f32().astype(float)
    if len(points) < 100 or not np.all(np.isfinite(points)):
        return None
    low, high = np.quantile(points, [0.02, 0.98], axis=0)
    center_xy = (low[:2] + high[:2]) / 2
    radius = float(np.clip((high[2] - support_z) / 2, 0.021, 0.059))
    lower_xy, upper_xy = center_xy - 0.025, center_xy + 0.025

    def normalized_surface(values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        radii = np.broadcast_to(values[2:], (3,))
        center = np.array([*values[:2], support_z + radii[-1]])
        return (points - center) / radii, radii

    def residual(values: np.ndarray) -> np.ndarray:
        normalized, radii = normalized_surface(values)
        return radii.min() * (np.linalg.norm(normalized, axis=1) - 1)

    def jacobian(values: np.ndarray) -> np.ndarray:
        normalized, radii = normalized_surface(values)
        length = np.linalg.norm(normalized, axis=1)
        # A point at the center contributes no directional derivative of
        # the norm. Select the first minimum radius at a scale tie.
        direction = np.divide(
            normalized, length[:, None], out=np.zeros_like(normalized),
            where=length[:, None] > 0,
        )
        scale = radii.min()
        center_derivative = -scale * direction / radii
        if len(values) == 3:
            radius_derivative = -1 - direction[:, 2]
            radius_derivative[length == 0] = -1
            return np.column_stack((center_derivative[:, :2], radius_derivative))
        radius_derivatives = center_derivative * normalized
        radius_derivatives[:, 2] += center_derivative[:, 2]
        radius_derivatives[:, np.argmin(radii)] += length - 1
        return np.column_stack((center_derivative[:, :2], radius_derivatives))

    def fit(radii: list[float]) -> np.ndarray | None:
        result = least_squares(
            residual, [*center_xy, *radii], jac=jacobian,
            bounds=([*lower_xy, *([0.02] * len(radii))], [*upper_xy, *([0.06] * len(radii))]),
            loss="huber", f_scale=0.002, max_nfev=30,
        )
        if not result.success or np.median(np.abs(result.fun)) > 0.004:
            return None
        return np.array([*result.x[:2], support_z + result.x[-1]])

    sphere = fit([radius])
    if sphere is None:
        return None
    ellipsoid = fit([radius] * 3)
    if ellipsoid is None or np.linalg.norm(sphere - ellipsoid) > 0.015:
        return sphere
    return (sphere + ellipsoid) / 2


def carried_surface_translation(reference: np.ndarray, observed: np.ndarray) -> np.ndarray | None:
    """Fit translation at the expected attachment orientation, with overlap checks."""
    surfaces = tuple(cloud[np.isfinite(cloud).all(axis=1)] for cloud in (reference, observed))
    if min(map(len, surfaces)) < 100:
        return None
    samples = []
    for cloud in surfaces:
        ordered = np.lexsort((cloud[:, 2], cloud[:, 1], cloud[:, 0]))
        cloud = cloud[ordered[::max(1, len(cloud) // 600)]]
        # An isolated planar face cannot constrain translation along its plane.
        if np.linalg.svd(cloud - np.mean(cloud, axis=0), compute_uv=False)[-1] < (
            0.002 * np.sqrt(len(cloud))
        ):
            return None
        samples.append(cloud)
    reference, observed = samples
    model, measured = cKDTree(reference), cKDTree(observed)
    bounds = np.array([0.040, 0.040, 0.020])

    def residual(offset: np.ndarray) -> np.ndarray:
        distances, _ = model.query(observed - offset)
        return distances

    centroid_delta = np.median(observed, axis=0) - np.median(reference, axis=0)
    fits = []
    for seed in (np.zeros(3), np.clip(centroid_delta, -bounds, bounds)):
        result = least_squares(
            residual, seed, bounds=(-bounds, bounds),
            loss="huber", f_scale=0.003, max_nfev=25, diff_step=0.0001,
        )
        offset = result.x
        if not result.success or np.any(np.abs(offset) >= bounds - 0.001):
            continue
        model_distances, _ = measured.query(reference + offset)
        observed_error = float(np.quantile(result.fun, 0.70))
        model_error = float(np.quantile(model_distances, 0.45))
        if max(observed_error, model_error) <= 0.005:
            fits.append((observed_error + model_error, offset))
    if not fits:
        return None
    fits.sort(key=lambda fit: fit[0])
    if len(fits) > 1 and fits[1][0] - fits[0][0] < 0.001:
        if np.linalg.norm(fits[1][1] - fits[0][1]) > 0.005:
            return None
    return fits[0][1]


def fit_round_shell(
    cloud: PointCloud2, support_z: float,
) -> RoundShell | None:
    """Fit the observed part of a round object constrained to the bench plane."""
    center = round_object_center(cloud, support_z)
    if center is None:
        return None
    points = cloud.points_f32()
    points = points[points[:, 2] > support_z + 0.008]
    step = max(1, len(points) // 450)
    if step > 1:
        # Voxel output order can change while representing the same surface.
        # Take the same spatial samples for the fit on each replay.
        ordered = np.lexsort((points[:, 2], points[:, 1], points[:, 0]))
        points = points[ordered[::step]]
    if len(points) < 100:
        return None
    height = center[2] - support_z
    surface = points - center

    def residual(horizontal_radii: np.ndarray) -> np.ndarray:
        radii = np.r_[horizontal_radii, height]
        return radii.min() * (np.linalg.norm(surface / radii, axis=1) - 1)

    fit = least_squares(
        residual, [height, height], bounds=(0.020, 0.060),
        loss="huber", f_scale=0.002, max_nfev=30,
    )
    shell_error = float(np.quantile(np.abs(fit.fun), 0.9))
    if not fit.success or shell_error > 0.006:
        return None
    radii = np.r_[fit.x, height]
    low, high = np.quantile(points, [0.05, 0.95], axis=0)
    observed_top = np.quantile(points[:, 2], 0.98)
    # A narrow patch can fit a shell even on a straight wall. Require enough
    # horizontal coverage and evidence for the modeled crown before using it.
    if np.any((high - low)[:2] < 0.7 * radii[:2]) or abs(observed_top - center[2] - height) > 0.008:
        return None
    return center, radii, shell_error, center[:2] - np.median(points[:, :2], axis=0)


def level_closing_axis(axes: np.ndarray) -> np.ndarray | None:
    """Keep both jaws at the same height while preserving the approach plane."""
    closing = axes[:, 1].copy()
    if abs(closing[2]) < 0.12:
        return None
    closing[2] = 0
    length = np.linalg.norm(closing)
    if length < 0.5:
        return None
    closing /= length
    approach = axes[:, 2] - (axes[:, 2] @ closing) * closing
    approach /= np.linalg.norm(approach)
    return np.column_stack([np.cross(closing, approach), closing, approach])


class GraspQualityFilter:
    def __init__(
        self,
        gripper: dict[str, Any],
        grasp_frame_to_tcp: list[list[float]],
        config: GraspQualityConfig,
        geometry: GripperGeometry,
    ) -> None:
        self._open_extents = np.asarray(gripper["extents_open"], dtype=float)
        self._open_offset = np.asarray(gripper["offset_open"], dtype=float)
        self._grasp_from_tcp = np.linalg.inv(np.asarray(grasp_frame_to_tcp, dtype=float))
        self.config = config
        self.geometry = geometry
        self._object_geometry: tuple[np.ndarray, int, np.ndarray] | None = None
        self._scene_geometry: tuple[np.ndarray, np.ndarray, cKDTree] | None = None
        self._sweep_geometry: tuple[
            np.ndarray, np.ndarray, GripperGeometry,
            dict[tuple[bytes, float, float, float, bool], str | None],
            dict[tuple[bytes, float, float], dict[float, str | None]],
        ] | None = None

    def contact_opening_fraction(self, report: dict[str, Any]) -> float | None:
        """Map one validated contact span onto the modeled open aperture."""
        retained = report.get("retained", ())
        if len(retained) != 1:
            return None
        width = retained[0].get("closing_span_m")
        if width is None:
            return None
        fraction = float(width / self._open_extents[0])
        return fraction if 0 < fraction <= 1 else None

    def shell_bite(
        self, transform: np.ndarray, shell: RoundShell,
    ) -> tuple[bool, float, float | None]:
        depth, pads = self._shell_bite_geometry(transform, shell)
        balance = None if pads is None else abs(pads[0] - pads[1])
        return depth <= SHELL_MAX_BITE_DEPTH_M and balance is not None and balance <= 0.009, depth, balance

    def fitted_shell_contact(
        self, tcp_pose: np.ndarray, shell: RoundShell, approach_distance: float,
    ) -> tuple[float, tuple[float, float]] | None:
        center, radii, _, _ = shell
        contact = self.geometry.ellipsoid_finger_contact(
            tcp_pose, center, radii, approach_distance=approach_distance,
            clearance=max(0.0035, self.config.clearance_m),
            jaw_travel=float(self._open_extents[0] / 2),
        )
        if contact is None or abs(contact[1][0] - contact[1][1]) > 0.005:
            return None
        return contact

    def fitted_shell_score(self, shell: RoundShell) -> float:
        # Map the measured shell residual to the proposal score range.
        return 1 - (shell[2] / 0.006) * (1 - self.config.min_raw_score)

    def _shell_bite_geometry(
        self, transform: np.ndarray, shell: RoundShell,
    ) -> tuple[float, tuple[float, float] | None]:
        center, radii, _, _ = shell
        depth = float((transform[:3, 3] - center) @ transform[:3, 2])
        contact = self.geometry.ellipsoid_finger_contact(
            transform, center, radii, approach_distance=0.0, clearance=0.0,
            jaw_travel=float(self._open_extents[0] / 2),
        )
        return depth, None if contact is None else contact[1]

    def shell_contact_corrections(
        self,
        attained: np.ndarray,
        shell: RoundShell,
        cloud: PointCloud2,
        scene: PointCloud2,
        *,
        support_z: float,
        raw_score: float,
        historical_fallback: bool,
        requested: np.ndarray | None = None,
        closing_fit_shift_m: float | None = None,
        capture_missed: bool = False,
    ) -> list[np.ndarray]:
        """Propose short, open-jaw corrections from a measured contact."""
        depth, pads = self._shell_bite_geometry(attained, shell)
        if cloud.frame_id != scene.frame_id or (
            pads is None and closing_fit_shift_m is None and not capture_missed
        ):
            return []
        balanced = pads is not None and abs(pads[0] - pads[1]) <= 0.009
        outside_bite_limit = depth > SHELL_MAX_BITE_DEPTH_M
        improve_depth = (
            pads is not None
            and SHELL_PREFERRED_BITE_DEPTH_M < depth <= SHELL_MAX_BITE_DEPTH_M + MAX_CONTACT_CORRECTION_M
        )
        if balanced and not improve_depth and closing_fit_shift_m is None and not capture_missed:
            return []

        scene_points = scene.points_f32()
        scene_points = scene_points[np.isfinite(scene_points).all(axis=1)]
        if len(scene_points) < 100:
            return []
        object_points = cloud.points_f32()
        scene_tree = cKDTree(scene_points)

        def clear(pose: np.ndarray) -> bool:
            return self.geometry.obstruction(
                pose, scene_points, scene_tree, object_points, support_z=support_z,
                clearance=self.config.clearance_m, approach_distance=0,
            ) is None

        if not clear(attained):
            return []
        axes = attained[:3, :3]
        header = Header(float(cloud.ts), cloud.frame_id)
        def checked_correction(target: np.ndarray) -> bool:
            shift = target[:3, 3] - attained[:3, 3]
            length = float(np.linalg.norm(shift))
            if not 0 < length <= MAX_CONTACT_CORRECTION_M or not clear(target):
                return False
            turn = Rotation.from_matrix(axes.T @ target[:3, :3]).as_rotvec()
            steps = max(2, int(np.ceil(length / .002)))
            for fraction in np.linspace(0, 1, steps + 1)[1:-1]:
                sample = attained.copy()
                sample[:3, 3] += fraction * shift
                sample[:3, :3] = axes @ Rotation.from_rotvec(fraction * turn).as_matrix()
                if not clear(sample):
                    return False
            proposal = GraspCandidate(Pose(
                position=target[:3, 3].tolist(),
                orientation=Rotation.from_matrix(target[:3, :3]).as_quat().tolist(),
            ), raw_score)
            supported, _ = self.filter(
                GraspCandidateArray(header, [proposal]), cloud, scene, support_z=support_z,
                approach_distance=0, historical_fallback=historical_fallback,
                stationary_close=True,
            )
            return bool(supported.candidates)

        if capture_missed and requested is not None:
            drift = requested[:3, 3] - attained[:3, 3]
            recovered = []
            for scale in (1.5, 1.0):
                target = requested.copy()
                target[:3, 3] = attained[:3, 3] + scale * drift
                if self.shell_bite(target, shell)[0] and checked_correction(target):
                    recovered.append(target)
            if recovered:
                return recovered

        forecasts: list[tuple[np.ndarray, np.ndarray]] = []
        if requested is not None:
            # The correction can change joint directions. Rank both the
            # measured insertion tendency and the opposite axial residual
            # seen after recentering. Neither forecast authorizes a close.
            residual = np.linalg.solve(requested, attained)
            insertion_bias = residual[:3, 3] / 2
            insertion_rotation = Rotation.from_rotvec(
                Rotation.from_matrix(residual[:3, :3]).as_rotvec() / 2
            ).as_matrix()
            correction_bias = insertion_bias.copy()
            correction_bias[2] = -residual[2, 3]
            forecasts.extend((
                (insertion_bias, insertion_rotation),
                (correction_bias, np.eye(3)),
            ))
        centering = (pads[0] - pads[1]) / 2 if pads is not None else 0.0
        rotations = tuple(Rotation.from_euler("y", pitch, degrees=True) for pitch in (0, -4, 4))
        corrections = []
        families = []
        if improve_depth:
            families.append((True, False))
        if not balanced or closing_fit_shift_m is not None:
            if depth <= SHELL_MAX_BITE_DEPTH_M:
                families.append((False, True))
            families.append((False, False))
        for prefer_deeper, lateral in families:
            depth_limit = SHELL_MAX_BITE_DEPTH_M
            if prefer_deeper:
                depth_limit = (
                    SHELL_MAX_BITE_DEPTH_M - 0.002 if outside_bite_limit else SHELL_PREFERRED_BITE_DEPTH_M
                )
                # Aim slightly past the preference so a small upward tracking
                # residual can still leave a deeper bite.
                max_plunge = 0.008 if outside_bite_limit else 0.005
                plunge = float(np.clip(depth - (depth_limit - 0.0015), 0.002, max_plunge))
                cross_shifts = (0.0, 0.002, -0.002)
                along_shifts = (0.0, 1.0) if balanced else (1.0, 1.25, 1.6)
                depths = (plunge, plunge + 0.001)
            elif lateral:
                cross_shifts = (0.0, 0.004, -0.004, 0.006, -0.006)
                along_shifts = (1.0, 1.25, 1.6)
                depths = (0.0,)
            else:
                cross_shifts = (0.0, 0.004, -0.004)
                along_shifts = (1.0, 1.25, 1.6)
                depths = (0.002, 0.004, 0.006)
            closing_shifts = [along * centering for along in along_shifts]
            if closing_fit_shift_m is not None:
                # The aperture miss is the minimum lateral adjustment. Try
                # additional room for the residual and the fitted pad travel.
                direction = np.sign(closing_fit_shift_m)
                closing_shifts.extend(
                    closing_fit_shift_m + direction * extra for extra in (0.001, 0.003, 0.006)
                )
            family = []
            for cross, closing_shift, deeper, turn in product(
                cross_shifts, closing_shifts, depths, rotations,
            ):
                shift = np.array([cross, closing_shift, -deeper])
                distance = float(np.linalg.norm(shift))
                if not 0 < distance <= MAX_CONTACT_CORRECTION_M:
                    continue
                world_shift = axes @ shift
                target = attained.copy()
                target[:3, :3] = axes @ turn.as_matrix()
                target[:3, 3] += world_shift
                usable, corrected_depth, balance = self.shell_bite(target, shell)
                if usable and balance is not None:
                    if corrected_depth > depth_limit:
                        continue
                    margin = min(depth_limit - corrected_depth, 0.009 - balance)
                    family.append(((margin, -distance), target))

            retained = 0
            # A short list from each family preserves a deeper option when a
            # lateral move cannot absorb the measured approach error.
            check_limit = 16 if closing_fit_shift_m is not None else 8
            for rank, target in sorted(family, key=lambda option: option[0], reverse=True)[:check_limit]:
                if not checked_correction(target):
                    continue
                forecast_clear = 0
                forecast_margin = rank[0]
                for bias, rotation in forecasts:
                    expected = target.copy()
                    expected[:3, 3] += expected[:3, :3] @ bias
                    expected[:3, :3] = expected[:3, :3] @ rotation
                    usable, predicted_depth, predicted_balance = self.shell_bite(expected, shell)
                    margin = (
                        -np.inf if predicted_balance is None
                        else min(depth_limit - predicted_depth, 0.009 - predicted_balance)
                    )
                    forecast_margin = min(forecast_margin, margin)
                    forecast_clear += int(usable and clear(expected))
                corrections.append((
                    (forecast_clear, prefer_deeper, lateral, forecast_margin, *rank), target,
                ))
                retained += 1
                if retained == 2:
                    break
            if any(rank[0] == len(forecasts) for rank, _ in corrections):
                break
        return [pose for _, pose in sorted(
            corrections, key=lambda option: option[0], reverse=True,
        )[:3]]

    def shell_candidates(
        self,
        cloud: PointCloud2,
        scene: PointCloud2,
        *,
        support_z: float,
        approach_distance: float,
        failed_grasps: list[np.ndarray] | None = None,
        fitted_shell: RoundShell | None = None,
        mixed_axes_only: bool = False,
    ) -> tuple[GraspCandidateArray, dict[str, Any]]:
        """Find a few fitted round-shell contacts before requesting sampled proposals."""
        header = Header(float(cloud.ts), cloud.frame_id)
        accepted: list[GraspCandidate] = []
        report: dict[str, Any] = {
            "proposal_source": "round_shell", "retained": [], "rejected": {},
        }
        fit = fitted_shell if fitted_shell is not None else fit_round_shell(cloud, support_z)
        if fit is None:
            report["rejected"]["round_shell"] = 1
            return GraspCandidateArray(header, accepted), report
        center, radii, shell_error, visible_side = fit
        if np.linalg.norm(visible_side) < 0.005:
            report["rejected"]["shell_view"] = 1
            return GraspCandidateArray(header, accepted), report
        visible_x, visible_y = visible_side
        yaw = round((np.degrees(np.arctan2(visible_y, visible_x)) + 90) / 15) * 15
        # Convert shell residual to the proposal score range without claiming a
        # learned probability. The same final geometry checks still apply.
        score = self.fitted_shell_score(fit)
        report["fit"] = {
            "center_m": center.tolist(), "radii_m": radii.tolist(), "shell_error_m": shell_error,
        }
        centered = np.zeros(2)
        offsets = [centered]
        base_distance = np.linalg.norm(center[:2])
        if base_distance > 0.01:
            toward_base = -center[:2] / base_distance
            tangent = np.array([-toward_base[1], toward_base[0]])
            # Try both sides of a small inward shift. The observed surface
            # and swept jaw checks decide whether either side is usable.
            offsets.extend(0.006 * toward_base + side * 0.003 * tangent for side in (-1, 1))

        def modeled_contacts():
            # A pitch around the closing axis keeps the pads level while
            # letting the approach lean. Try that before banking the jaws.
            upright = (
                (0.036, "ZY", (0, 5, -5), (-15, 15)),
                (0.038, "ZY", (-15, 15), (0,)),
                (0.038, "ZY", (-5, 5, -10, 10), (0,)),
                (0.038, "ZY", (-10, 10, -15, 15), (10, -10)),
                (0.038, "ZX", (5,), (0, 10, -10)),
            )
            wider_search = (
                (bite, "ZX", (10, 20), turns)
                for bite, turns in product((0.032, 0.038, 0.044), ((0,), (15, -15)))
            )
            # A combined pitch and bank can reach around a blocked side
            # while leaving both pads within the measured closing envelope.
            mixed_axes = (
                (bite, "ZYX", ((pitch, bank),), (turn,))
                for bite, pitch, bank, turn in product(
                    (0.038, 0.044), (-27, 27), (-12, 12), (-50, -35, 35, 50)
                )
            )
            # The long pad face can reach an off-centre chord when points
            # around the crown block approaches through the fitted centre.
            lateral = (0.040, "ZY", (-25, 25), (-90, 90))
            search = mixed_axes if mixed_axes_only else (*upright, *wider_search, lateral)
            for family in search:
                bite, axes_order, tilts, turns = family
                options = []
                for turn, tilt in product(turns, tilts):
                    angles = (yaw + turn, *tilt) if isinstance(tilt, tuple) else (yaw + turn, tilt)
                    rotation = Rotation.from_euler(axes_order, angles, degrees=True)
                    axes = rotation.as_matrix()
                    tcp = np.eye(4)
                    tcp[:3, :3] = axes
                    nominal = center + axes[:, 2] * bite
                    if family is lateral:
                        offset = 0.5 * min(radii[:2]) * axes[:, 0]
                        positions = [nominal - offset, nominal + offset]
                    else:
                        shifts = offsets if bite == 0.038 else [centered]
                        if axes_order in ("ZY", "ZYX") or tilt == 5:
                            across = axes[:2, 0] / np.linalg.norm(axes[:2, 0])
                            shifts = [*shifts, *(d * across for d in (-.004, .004, -.008, .008))]
                        positions = [nominal + np.array([*shift, 0.0]) for shift in shifts]
                    for point in positions:
                        tcp[:3, 3] = point
                        contact = self.fitted_shell_contact(tcp, fit, approach_distance)
                        if contact is None:
                            continue
                        margin, pads = contact
                        options.append((bite, margin, pads, rotation, tcp[:3, 3].copy()))
                report["modeled_contacts"] += len(options)
                yield from sorted(options, key=lambda item: (abs(item[2][0] - item[2][1]), -item[1]))

        report["modeled_contacts"] = 0
        for bite, margin, pads, rotation, position in modeled_contacts():
            candidate = GraspCandidate(
                Pose(position=position.tolist(), orientation=rotation.as_quat().tolist()), score,
            )
            # The RGB-D cloud does not observe the back of the object. A
            # modeled bilateral bite still needs measured scene and capture checks.
            selected, checked = self.filter(
                GraspCandidateArray(header, [candidate]), cloud, scene, support_z=support_z,
                approach_distance=approach_distance, failed_grasps=failed_grasps,
                historical_fallback=True,
            )
            for reason, count in checked["rejected"].items():
                report["rejected"][reason] = report["rejected"].get(reason, 0) + count
            if selected.candidates:
                accepted.append(selected.candidates[0])
                report["retained"].append(checked["retained"][0] | {
                    "proposal_source": "round_shell",
                    "fitted_bite_m": bite,
                    "checked_standoff": approach_distance,
                    "historical_fallback": True,
                    "fitted_sweep_margin_m": margin,
                    "fitted_pad_contact_travel_m": list(pads),
                })
            if len(accepted) == (12 if self.config.tracking_error_samples else 3):
                break
        if accepted and self.config.tracking_error_samples:
            ranked = self._rank_shell_contacts(header, accepted, report, cloud, scene, support_z, fit)
            accepted = [candidate for candidate, _ in ranked]
            report["retained"] = [item for _, item in ranked]
        return GraspCandidateArray(header, accepted), report

    def _rank_shell_contacts(
        self,
        header: Header,
        candidates: list[GraspCandidate],
        report: dict[str, Any],
        cloud: PointCloud2,
        scene: PointCloud2,
        support_z: float,
        shell: RoundShell,
    ) -> list[tuple[GraspCandidate, dict[str, Any]]]:
        """Prefer measured tracking headroom among already checked contacts."""
        points = cloud.points_f32()
        scene_points = scene.points_f32()
        scene_points = scene_points[np.isfinite(scene_points).all(axis=1)]
        scene_tree = cKDTree(scene_points)
        tracking_samples = [
            (np.asarray(world_offset), Rotation.from_rotvec(tool_rotation, degrees=True).as_matrix())
            for world_offset, tool_rotation in self.config.tracking_error_samples
        ]
        ranked = []
        for candidate, item in zip(candidates, report["retained"], strict=True):
            nominal = pose_matrix(candidate)
            passes = 0
            for offset, rotation in tracking_samples:
                expected = nominal.copy()
                expected[:3, 3] += offset
                expected[:3, :3] = nominal[:3, :3] @ rotation
                if not self.shell_bite(expected, shell)[0]:
                    continue
                if self.geometry.obstruction(
                    expected, scene_points, scene_tree, points, support_z=support_z,
                    clearance=self.config.clearance_m, approach_distance=0,
                ) is not None:
                    continue
                proposal = GraspCandidate(Pose(
                    position=expected[:3, 3].tolist(),
                    orientation=Rotation.from_matrix(expected[:3, :3]).as_quat().tolist(),
                ), item["raw_score"])
                supporting, _ = self.filter(
                    GraspCandidateArray(header, [proposal]), cloud, scene, support_z=support_z,
                    approach_distance=0, historical_fallback=True, stationary_close=True,
                )
                passes += int(bool(supporting.candidates))
            item["tracking_samples_passed"] = passes
            ranked.append((candidate, item))
        ranked.sort(key=lambda option: (
            -option[1]["tracking_samples_passed"], option[1]["tilt_deg"],
            -option[1]["capture_reserve"],
        ))
        # Keep three alternatives, preferring distinct approaches for retry.
        selected: list[tuple[GraspCandidate, dict[str, Any]]] = []
        nearby = []
        for candidate, item in ranked:
            proposed = pose_matrix(candidate)
            if any(
                similar_grasp(proposed, pose_matrix(other), 0.004, 5)
                for other, _ in selected
            ):
                nearby.append((candidate, item))
                continue
            selected.append((candidate, item))
            if len(selected) == 3:
                break
        return (selected + nearby)[:3]

    def filter(
        self,
        candidates: GraspCandidateArray,
        object_cloud: PointCloud2,
        scene_cloud: PointCloud2,
        *,
        support_z: float,
        approach_distance: float,
        failed_grasps: list[np.ndarray] | None = None,
        historical_fallback: bool = False,
        stationary_close: bool = False,
    ) -> tuple[GraspCandidateArray, dict[str, Any]]:
        if stationary_close and approach_distance != 0:
            raise ValueError("Stationary jaw clearance requires zero approach distance")
        cfg = self.config
        points = object_cloud.points_f32().astype(float, copy=False)
        report: dict[str, Any] = {
            "raw_candidates": len(candidates.candidates),
            "object_points": len(points),
            "rejected": {},
            "retained": [],
            "sweep_blocked": [],
            "collision_blocked": [],
            "capture_blocked": [],
        }
        if historical_fallback:
            report["historical_fallback"] = True
        if stationary_close:
            report["stationary_close"] = True

        def reject(reason: str) -> None:
            report["rejected"][reason] = report["rejected"].get(reason, 0) + 1

        def empty(reason: str):
            report["rejected"][reason] = len(candidates.candidates)
            return GraspCandidateArray(candidates.header, []), report

        if (
            candidates.header.frame_id != object_cloud.frame_id
            or scene_cloud.frame_id != object_cloud.frame_id
        ):
            return empty("frame_mismatch")
        if not np.all(np.isfinite(points)):
            return empty("nonfinite_object_points")
        if len(points) < cfg.min_object_points:
            return empty("insufficient_object_points")
        object_geometry = self._object_geometry
        if object_geometry is None or not np.array_equal(object_geometry[0], points):
            voxels = np.unique(np.floor(points / cfg.voxel_size_m).astype(np.int64), axis=0)
            report["occupied_voxels"] = len(voxels)
            if len(voxels) < cfg.min_occupied_voxels:
                return empty("insufficient_object_coverage")
            # PCA normals, consistently oriented away from the observed centroid.
            _, neighbors = cKDTree(points).query(points, k=min(20, len(points)))
            patches = points[neighbors]
            patches = patches - patches.mean(axis=1, keepdims=True)
            _, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", patches, patches))
            normals = vectors[:, :, 0]
            normals *= np.where(
                np.sum(normals * (points - points.mean(axis=0)), axis=1) < 0, -1, 1
            )[:, None]
            object_geometry = points, len(voxels), normals
            self._object_geometry = object_geometry
        _, occupied_voxels, normals = object_geometry
        report["occupied_voxels"] = occupied_voxels

        scene_points = scene_cloud.points_f32()
        scene_geometry = self._scene_geometry
        # Cloud messages can be modified in place. Match coordinates against
        # a private snapshot before reusing an index for another grasp check.
        if scene_geometry is None or not np.array_equal(scene_geometry[0], scene_points):
            scene_snapshot = scene_points.copy()
            scene = scene_snapshot[np.all(np.isfinite(scene_snapshot), axis=1)].astype(float)
            if len(scene) < 100:
                return empty("insufficient_scene_geometry")
            scene_geometry = scene_snapshot, scene, cKDTree(scene)
            self._scene_geometry = scene_geometry
        _, scene, tree = scene_geometry
        cached_points, _, _ = object_geometry
        key_geometry = (cached_points, scene, self.geometry)
        sweep_geometry = self._sweep_geometry
        if sweep_geometry is None or any(
            active is not previous for active, previous in zip(key_geometry, sweep_geometry[:3])
        ):
            sweep_geometry = (*key_geometry, {}, {})
            self._sweep_geometry = sweep_geometry
        sweep_checks, path_samples = sweep_geometry[3:]
        physical_half_width = self._open_extents[0] / 2
        half_width = physical_half_width - cfg.jaw_margin_m
        interior_limits = np.concatenate(([half_width], self._open_extents[1:] / 2))
        interior_limits -= cfg.preferred_capture_margin_m
        proposals = candidates.candidates
        poses = np.broadcast_to(np.eye(4), (len(proposals), 4, 4)).copy()
        quaternions = [candidate.pose.orientation.to_list() for candidate in proposals]
        poses[:, :3, :3] = Rotation.from_quat(np.asarray(quaternions).reshape(-1, 4)).as_matrix()
        positions = [candidate.pose.position.to_list() for candidate in proposals]
        poses[:, :3, 3] = np.asarray(positions).reshape(-1, 3)
        scores = np.asarray([candidate.score for candidate in proposals])
        tilts = np.degrees(np.arccos(np.clip(poses[:, 2, 2], -1, 1)))
        if historical_fallback:
            follows_approach = (tilts <= _HISTORICAL_TOP_MAX_TILT_DEG) | (
                (tilts >= _HISTORICAL_SIDE_MIN_TILT_DEG) & (tilts <= 90.0)
            )
        else:
            follows_approach = tilts <= cfg.max_tilt_deg
        finite = np.isfinite(scores) & np.all(np.isfinite(poses), axis=(1, 2))
        scored = finite & (scores >= cfg.min_raw_score)
        for reason, rejected in (
            ("invalid_proposal", ~finite),
            ("low_raw_score", finite & ~scored),
            ("approach_tilt", scored & ~follows_approach),
        ):
            if count := int(np.count_nonzero(rejected)):
                report["rejected"][reason] = count

        survivors = []
        for index in np.flatnonzero(scored & follows_approach).tolist():
            candidate = proposals[index]
            tcp = poses[index]
            tilt = float(tilts[index])
            if any(
                similar_grasp(tcp, failed, 2 * cfg.diversity_distance_m, cfg.diversity_angle_deg)
                for failed in failed_grasps or []
            ):
                reject("previously_failed_grasp")
                continue
            grasp = tcp @ self._grasp_from_tcp
            local = (points - grasp[:3, 3]) @ grasp[:3, :3] - self._open_offset
            # Evaluate fit in the Y/Z contact slab BEFORE clipping the closing axis.
            slab = np.all(np.abs(local[:, 1:]) <= self._open_extents[1:] / 2, axis=1)
            if np.count_nonzero(slab) < cfg.min_capture_points:
                report["capture_blocked"].append(index)
                reject("insufficient_capture_support")
                continue
            lo, hi = _closing_span_bounds(local[slab, 0])
            spans_jaws = hi - lo >= cfg.min_closing_span_m
            fit_width = half_width
            if lo < -half_width or hi > half_width or not spans_jaws:
                physically_fits = stationary_close and spans_jaws and (
                    -physical_half_width <= lo and hi <= physical_half_width
                )
                if stationary_close:
                    shift = None
                    if cfg.min_closing_span_m <= hi - lo < 2 * half_width:
                        if hi > half_width and lo >= -half_width:
                            shift = hi - half_width
                        elif lo < -half_width and hi <= half_width:
                            shift = lo + half_width
                    report["closing_fit"] = {
                        "bounds_m": [lo, hi],
                        "half_aperture_m": half_width,
                        "physical_half_aperture_m": physical_half_width,
                        "minimum_span_m": cfg.min_closing_span_m,
                    }
                    if physically_fits:
                        report["closing_fit"]["fits_physical_aperture"] = True
                    elif shift is not None and abs(shift) < MAX_CONTACT_CORRECTION_M:
                        report["closing_fit"]["recoverable_shift_m"] = float(shift)
                if not physically_fits:
                    reject("object_does_not_fit")
                    continue
                fit_width = physical_half_width
            capture = slab & (np.abs(local[:, 0]) <= fit_width)
            n = int(capture.sum())
            if n < cfg.min_capture_points or n / len(points) < cfg.min_capture_fraction:
                report["capture_blocked"].append(index)
                reject("insufficient_capture_fraction")
                continue
            width = hi - lo
            local_normals = normals @ grasp[:3, :3]
            left = (
                capture
                & (local[:, 0] <= lo + width * 0.25)
                & (local_normals[:, 0] <= -cfg.min_contact_normal_alignment)
            )
            right = (
                capture
                & (local[:, 0] >= hi - width * 0.25)
                & (local_normals[:, 0] >= cfg.min_contact_normal_alignment)
            )
            left_count, right_count = int(left.sum()), int(right.sum())
            if not historical_fallback and min(left_count, right_count) < cfg.min_contact_points_per_side:
                reject("insufficient_opposing_contacts")
                continue
            if historical_fallback:
                capture_center = abs(float(local[capture, 0].mean()))
                capture_center_limit = self._open_extents[0] * 0.28
                if capture_center > capture_center_limit:
                    reject("off_center_capture")
                    continue
            pose_key = (tcp.tobytes(), support_z, cfg.clearance_m)
            sweep_key = (*pose_key, approach_distance, stationary_close)
            try:
                reason = sweep_checks[sweep_key]
            except KeyError:
                # Only insertion checks reuse samples. Scope the memo to this
                # exact pose, collision model, and immutable cloud snapshots.
                samples = None
                if approach_distance > 0 and not stationary_close:
                    samples = path_samples.get(pose_key)
                    if samples is None and len(path_samples) < 2048:
                        samples = path_samples[pose_key] = {}
                reason = self.geometry.obstruction(
                    tcp,
                    scene,
                    tree,
                    points,
                    support_z=support_z,
                    clearance=cfg.clearance_m,
                    approach_distance=approach_distance,
                    stationary_close=stationary_close,
                    sample_checks=samples,
                )
                # Keep repeated fallback/retry checks for the current cloud
                # bounded even when a scene is held for a long time.
                if len(sweep_checks) < 8192:
                    sweep_checks[sweep_key] = reason
            if reason:
                if reason in ("scene_insertion_collision", "palm_object_collision"):
                    report["sweep_blocked"].append(index)
                if reason in (
                    "support_plane_collision", "scene_insertion_collision", "palm_object_collision"
                ):
                    report["collision_blocked"].append(index)
                reject(reason)
                continue
            if historical_fallback:
                support_quality = min(1.0, n / (cfg.min_capture_points * 3))
                span_quality = min(1.0, width / (self._open_extents[0] * 0.55))
                center_quality = max(0.0, 1.0 - capture_center / capture_center_limit)
                quality = float(candidate.score) * (
                    0.35 + 0.65 * np.mean([support_quality, span_quality, center_quality])
                )
                if tilt >= _HISTORICAL_SIDE_MIN_TILT_DEG:
                    quality *= _HISTORICAL_SIDE_SCORE_SCALE
            else:
                center = abs(float((lo + hi) / 2))
                center_quality = max(0, 1 - center / half_width)
                balance = min(left_count, right_count) / max(left_count, right_count)
                quality = (
                    float(candidate.score)
                    * (0.5 + 0.5 * np.mean([center_quality, balance, n / len(points)]))
                )
            # Give gently tilted approaches room to compete while favoring
            # vertical contact. Both fallback and strict candidates use it.
            quality *= (
                cfg.tilt_score_floor + (1 - cfg.tilt_score_floor) * np.cos(np.radians(tilt)) ** 4
            )
            support_clearance = self.geometry.support_clearance(
                tcp, support_z, stationary_close=stationary_close,
            )
            # Favor room for tracking error at contact while retaining every
            # pose that already passed the existing clearance checks.
            preferred = max(cfg.clearance_m, cfg.preferred_support_clearance_m)
            quality *= 0.5 + 0.5 * min(1.0, support_clearance / preferred)
            # Favor points that stay inside the jaws under small pose errors.
            # The nominal and attained capture checks still use the full band.
            interior = np.all(
                np.abs(local[capture]) <= interior_limits,
                axis=1,
            )
            capture_reserve = float(np.count_nonzero(interior) / n)
            quality *= 0.5 + 0.5 * capture_reserve
            metrics = {
                "raw_score": float(candidate.score),
                "quality_score": quality,
                "tilt_deg": tilt,
                "capture_points": n,
                "capture_fraction": n / len(points),
                "capture_reserve": capture_reserve,
                "closing_span_m": float(width),
                "left_contact_points": left_count,
                "right_contact_points": right_count,
                "support_clearance_m": support_clearance,
            }
            survivors.append((quality, candidate, tcp, metrics))
        survivors.sort(key=lambda item: item[0], reverse=True)
        selected = []
        for item in survivors:
            if any(
                similar_grasp(item[2], other[2], cfg.diversity_distance_m, cfg.diversity_angle_deg)
                for other in selected
            ):
                reject("duplicate_grasp")
                continue
            if len(selected) >= cfg.max_candidates:
                reject("candidate_limit")
                continue
            selected.append(item)
        report["retained"] = [item[3] for item in selected]
        return GraspCandidateArray(
            candidates.header, [GraspCandidate(item[1].pose, score=item[0]) for item in selected]
        ), report
