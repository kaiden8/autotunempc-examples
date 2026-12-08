"""Heading-aware footprints and a Euclidean signed distance field.

Elongated hulls (skid-steer, Ackermann, USV) are a 2- or 3-circle capsule along
the centerline. The quadrotor and the unicycle stay a single disc. Corridor
walls use the small circle radius, not the circumscribed circle, so a gap that
physically fits the hull is not rejected.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from autotunempc_sample.planner.dynamics import DynamicsModel


@dataclass(frozen=True)
class Footprint:
    """Body discs in the vehicle frame. ``offsets_m`` lie on the centerline."""

    radius_m: float
    safety_margin_m: float
    length_m: float
    width_m: float
    offsets_m: tuple[float, ...]

    @property
    def inflation_m(self) -> float:
        return float(self.radius_m + self.safety_margin_m)

    @property
    def single_disc(self) -> bool:
        return len(self.offsets_m) <= 1


def _capsule(length: float, width: float, margin: float) -> Footprint:
    radius = 0.5 * float(width)
    half = 0.5 * float(length)
    inset = max(0.0, half - radius)
    if inset <= 0.04:
        offsets = (0.0,)
    elif inset > 0.75 * radius:
        offsets = (-inset, 0.0, inset)
    else:
        offsets = (-inset, inset)
    return Footprint(radius, margin, length, width, offsets)


# width is the full beam. radius_m is the disc radius (half-beam or rotor span).
_FOOTPRINTS = {
    "icr_skid_steer": _capsule(0.70, 0.44, 0.05),
    "ackermann": _capsule(0.90, 0.44, 0.03),
    "unicycle": Footprint(0.18, 0.04, 0.46, 0.36, (0.0,)),
    "unicycle_kinematics": Footprint(0.18, 0.04, 0.46, 0.36, (0.0,)),
    "unicycle_accel": Footprint(0.18, 0.04, 0.46, 0.36, (0.0,)),
    "turtlebot4": Footprint(0.171, 0.04, 0.342, 0.339, (0.0,)),
    "clearpath_jackal": _capsule(0.508, 0.430, 0.05),
    "f1tenth_ackermann": _capsule(0.52, 0.30, 0.04),
    "generic_rover": _capsule(0.65, 0.50, 0.05),
    "marine_usv": _capsule(1.25, 0.72, 0.12),
    "quadrotor_3d": Footprint(0.22, 0.06, 0.44, 0.44, (0.0,)),
    "quadrotor": Footprint(0.22, 0.06, 0.44, 0.44, (0.0,)),
}

_CLASS_NAMES = {
    "IcrSkidSteerModel": "icr_skid_steer",
    "AckermannModel": "ackermann",
    "UnicycleKinematicModel": "unicycle",
    "UnicycleAccelModel": "unicycle_accel",
    "MarineUSVModel": "marine_usv",
    "QuadrotorOuterModel": "quadrotor_3d",
    "ThermalValveModel": "thermal_valve_process",
    "AntiSwayCraneModel": "anti_sway_crane",
    "Electromechanical1DofModel": "electromechanical_1dof",
}


def plant_key(model: DynamicsModel) -> str:
    named = getattr(model, "plant_name", None)
    if named:
        return str(named)
    return _CLASS_NAMES.get(type(model).__name__, type(model).__name__)


def footprint_for(model: DynamicsModel) -> Footprint:
    key = plant_key(model)
    if key in _FOOTPRINTS:
        return _FOOTPRINTS[key]
    return Footprint(0.0, 0.0, 0.0, 0.0, (0.0,))


def disc_offsets(body: Footprint) -> np.ndarray:
    """Centerline capsule plus discs that put every chassis corner on a circle.

    A centerline capsule whose radius is the half-width leaves the rectangle
    corners outside the discs. Each extra center sits ``r/sqrt(2)`` inside a
    corner, so that corner lands on the circle and does not overhang.
    """

    radius = float(body.inflation_m)
    rows = [(float(offset), 0.0) for offset in body.offsets_m]
    if radius > 1.0e-6 and body.length_m > 0.0 and body.width_m > 0.0:
        inset = radius / math.sqrt(2.0)
        half_l = 0.5 * float(body.length_m)
        half_w = 0.5 * float(body.width_m)
        for sx in (-1.0, 1.0):
            for sy in (-1.0, 1.0):
                rows.append((sx * (half_l - inset), sy * (half_w - inset)))
    return np.asarray(rows, dtype=float)


def footprint_circles(model: DynamicsModel) -> list[dict[str, float]]:
    """Body-frame discs. ``x`` is forward of the reference point."""

    body = footprint_for(model)
    radius = body.inflation_m
    return [{"x": float(point[0]), "y": float(point[1]), "r": radius} for point in disc_offsets(body)]


def _obstacle_arrays(obstacles) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    centers = []
    radii = []
    heights = []
    speeds = []
    margins = []
    for item in obstacles or []:
        if isinstance(item, dict):
            centers.append((float(item.get("x", 0.0)), float(item.get("y", 0.0))))
            radii.append(float(item.get("radius", 0.0)))
            margins.append(float(item.get("margin", 0.0) or 0.0))
            heights.append(float(item.get("height", np.inf)))
            speeds.append((
                float(item.get("vx", 0.0) or 0.0),
                float(item.get("vy", 0.0) or 0.0),
                float(item.get("vz", 0.0) or 0.0),
            ))
        else:
            centers.append((float(item.x), float(item.y)))
            radii.append(float(item.radius))
            margins.append(float(getattr(item, "margin", 0.0) or 0.0))
            heights.append(float(getattr(item, "height", np.inf)))
            speeds.append((
                float(getattr(item, "vx", 0.0) or 0.0),
                float(getattr(item, "vy", 0.0) or 0.0),
                float(getattr(item, "vz", 0.0) or 0.0),
            ))
    if not centers:
        return np.zeros((0, 2)), np.zeros(0), np.zeros(0), np.zeros((0, 3)), np.zeros(0)
    return (
        np.asarray(centers, dtype=float),
        np.asarray(radii, dtype=float),
        np.asarray(heights, dtype=float),
        np.asarray(speeds, dtype=float),
        np.asarray(margins, dtype=float),
    )


class Scene:
    """Inflated obstacles plus an optional heading-aligned corridor."""

    def __init__(
        self,
        obstacles,
        inflation_m: float,
        *,
        corridor_half_width: float | None = None,
        corridor_heading: float = 0.0,
        corridor_origin: np.ndarray | None = None,
        offsets_m: tuple[float, ...] = (0.0,),
    ) -> None:
        raw_centers, raw_radii, heights, speeds, margins = _obstacle_arrays(obstacles)
        self.inflation_m = float(max(0.0, inflation_m))
        self.velocity = speeds
        raw_offsets = np.asarray(offsets_m, dtype=float)
        if raw_offsets.ndim == 1:
            self.offsets = np.column_stack((raw_offsets.reshape(-1), np.zeros(raw_offsets.size)))
        else:
            self.offsets = raw_offsets.reshape(-1, 2)
        self.raw_radii = raw_radii
        self.centers = raw_centers
        self.heights = heights
        # Reported clearance is footprint inflation. Planning rejects the safety margin too.
        self.radii = raw_radii + self.inflation_m
        # One isolated obstacle gets a little extra air so a shorter wheelbase
        # tracking the curve does not nick the hull. A gate row is already tight.
        stand_off = 0.03 if raw_radii.size <= 1 else 0.0
        self.avoid_radii = self.radii + margins + stand_off
        self.corridor_half = None
        self.corridor_limit = None
        self.corridor_side = np.array([-math.sin(corridor_heading), math.cos(corridor_heading)])
        self.corridor_origin = np.zeros(2) if corridor_origin is None else np.asarray(corridor_origin, dtype=float).reshape(2)
        if corridor_half_width is not None and math.isfinite(float(corridor_half_width)):
            self.corridor_limit = float(corridor_half_width)
            self.corridor_half = float(corridor_half_width) - self.inflation_m
        self._pinched = self.corridor_half is not None and self.corridor_half <= 1.0e-6
        self.esdf = None
        self.esdf_origin = np.zeros(2)
        self.esdf_res = 0.05

    @property
    def moving(self) -> bool:
        return bool(self.velocity.size) and float(np.max(np.abs(self.velocity))) > 1.0e-9

    def center_at(self, index: int, time_s: float) -> np.ndarray:
        return self.centers[index] + self.velocity[index, :2] * float(time_s)

    def clearance_timed(self, xy: np.ndarray, yaw: np.ndarray, times: np.ndarray) -> np.ndarray:
        """Clearance of each pose against obstacles that have moved by ``times``."""

        centers = self.world_centers(xy, yaw)
        stamps = np.asarray(times, dtype=float).reshape(-1)
        best = np.full(len(stamps), np.inf)
        if not self.radii.size:
            return best
        for index, radius in enumerate(self.radii):
            shifted = self.center_at(index, 0.0) + self.velocity[index, :2] * stamps[:, None]
            delta = centers - shifted[:, None, :]
            distance = np.linalg.norm(delta, axis=2) - float(radius)
            best = np.minimum(best, np.min(distance, axis=1))
        return best

    def flies_clear_timed(self, xyz: np.ndarray, times: np.ndarray, *, vertical_margin: float = 0.15) -> bool:
        pts = np.asarray(xyz, dtype=float).reshape(-1, 3)
        stamps = np.asarray(times, dtype=float).reshape(-1)
        if not self.radii.size:
            return True
        for index, (radius, height) in enumerate(zip(self.radii, self.heights)):
            center = self.center_at(index, 0.0) + self.velocity[index, :2] * stamps[:, None]
            altitude = float(height) + self.velocity[index, 2] * stamps
            inside = np.hypot(pts[:, 0] - center[:, 0], pts[:, 1] - center[:, 1]) <= radius
            if not np.any(inside):
                continue
            if not np.all(pts[inside, 2] >= altitude[inside] + vertical_margin):
                return False
        return True

    def build_esdf(self, hint_xy, *, pad: float = 4.0, res: float = 0.05) -> None:
        """One EDT of the inflated obstacle mask. Later checks are array lookups."""

        from scipy.ndimage import distance_transform_edt

        hint = np.asarray(hint_xy, dtype=float).reshape(-1, 2)
        if self.centers.size:
            hint = np.vstack((hint, self.centers))
        lo = np.min(hint, axis=0) - float(pad)
        hi = np.max(hint, axis=0) + float(pad)
        res = float(res)
        width = int(max(8, math.ceil((hi[0] - lo[0]) / res)))
        height = int(max(8, math.ceil((hi[1] - lo[1]) / res)))
        if width * height > 350_000:
            res *= math.sqrt((width * height) / 350_000.0)
            width = int(max(8, math.ceil((hi[0] - lo[0]) / res)))
            height = int(max(8, math.ceil((hi[1] - lo[1]) / res)))
        gx = lo[0] + (np.arange(width) + 0.5) * res
        gy = lo[1] + (np.arange(height) + 0.5) * res
        xx, yy = np.meshgrid(gx, gy)
        occupied = np.zeros(xx.shape, dtype=bool)
        grown = self.avoid_radii if self.avoid_radii.size else self.raw_radii + self.inflation_m
        for center, radius in zip(self.centers, grown):
            occupied |= (xx - center[0]) ** 2 + (yy - center[1]) ** 2 <= radius * radius
        if self.corridor_half is not None:
            lateral = (xx - self.corridor_origin[0]) * self.corridor_side[0] + (yy - self.corridor_origin[1]) * self.corridor_side[1]
            occupied |= np.abs(lateral) > self.corridor_half
        outside = distance_transform_edt(~occupied) * res
        inside = distance_transform_edt(occupied) * res
        self.esdf = outside - inside
        self.esdf_origin = lo
        self.esdf_res = res

    def diagnose(self, start_xy, goal_xy, start_yaw: float = 0.0, goal_yaw: float = 0.0) -> str:
        if self._pinched:
            return "corridor narrower than vehicle footprint"
        goal = np.asarray(goal_xy, dtype=float).reshape(1, 2)
        start = np.asarray(start_xy, dtype=float).reshape(1, 2)
        if self.clearance_poses(goal, np.array([goal_yaw]))[0] < 0.0:
            return "goal inside inflated obstacle"
        if self.clearance_poses(start, np.array([start_yaw]))[0] < 0.0:
            return "start inside inflated obstacle"
        return ""

    def world_centers(self, xy: np.ndarray, yaw: np.ndarray) -> np.ndarray:
        """Disc centers. Shape ``(N, K, 2)``."""

        points = np.asarray(xy, dtype=float).reshape(-1, 2)
        heading = np.asarray(yaw, dtype=float).reshape(-1)
        cosine = np.cos(heading)[:, None]
        sine = np.sin(heading)[:, None]
        longitudinal = self.offsets[:, 0][None, :]
        lateral = self.offsets[:, 1][None, :]
        return np.stack(
            (
                points[:, 0:1] + longitudinal * cosine - lateral * sine,
                points[:, 1:2] + longitudinal * sine + lateral * cosine,
            ),
            axis=-1,
        )

    def _esdf_lookup(self, xy: np.ndarray) -> np.ndarray:
        points = np.asarray(xy, dtype=float).reshape(-1, 2)
        if self.esdf is None:
            return self._exact_clearance(points)
        grid = (points - self.esdf_origin) / self.esdf_res - 0.5
        ix = np.rint(grid[:, 0]).astype(int)
        iy = np.rint(grid[:, 1]).astype(int)
        inside = (ix >= 0) & (iy >= 0) & (ix < self.esdf.shape[1]) & (iy < self.esdf.shape[0])
        values = np.full(len(points), -1.0)
        if np.any(inside):
            values[inside] = self.esdf[iy[inside], ix[inside]]
        return values

    def _exact_clearance(self, points: np.ndarray) -> np.ndarray:
        best = np.full(len(points), np.inf)
        if self.radii.size:
            delta = points[:, None, :] - self.centers[None, :, :]
            dist = np.sqrt(np.sum(delta * delta, axis=2)) - self.radii
            best = np.min(dist, axis=1)
        if self.corridor_half is not None:
            lateral = (points - self.corridor_origin) @ self.corridor_side
            best = np.minimum(best, self.corridor_half - np.abs(lateral))
        return best

    def clearance_poses(self, xy: np.ndarray, yaw: np.ndarray) -> np.ndarray:
        centers = self.world_centers(xy, yaw)
        flat = centers.reshape(-1, 2)
        values = self._esdf_lookup(flat).reshape(centers.shape[0], centers.shape[1])
        return np.min(values, axis=1)

    def clearance(self, points: np.ndarray) -> np.ndarray:
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if pts.size == 0:
            return np.zeros(0)
        return self.clearance_poses(pts, np.zeros(len(pts)))

    def hits(self, points: np.ndarray, margin: float = 0.0) -> np.ndarray:
        return self.clearance(points) < float(margin)

    def hits_poses(self, xy: np.ndarray, yaw: np.ndarray, margin: float = 0.0) -> np.ndarray:
        return self.clearance_poses(xy, yaw) < float(margin)

    def flies_clear(self, xyz: np.ndarray, *, vertical_margin: float = 0.15) -> bool:
        """True when every sample is outside a cylinder or above its top."""

        pts = np.asarray(xyz, dtype=float).reshape(-1, 3)
        if not self.radii.size:
            return True
        for center, radius, height in zip(self.centers, self.radii, self.heights):
            inside = np.hypot(pts[:, 0] - center[0], pts[:, 1] - center[1]) <= radius
            if not np.any(inside):
                continue
            if not np.all(pts[inside, 2] >= float(height) + vertical_margin):
                return False
        return True

    def path_clear(self, points: np.ndarray, spacing: float = 0.1) -> bool:
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if len(pts) == 0:
            return True
        dense = _densify(pts, spacing)
        if len(dense) < 2:
            return not bool(self.hits(dense)[0])
        step = np.gradient(dense, axis=0)
        yaw = np.arctan2(step[:, 1], step[:, 0])
        return not bool(np.any(self.clearance_poses(dense, yaw) < -1.0e-6))

    def min_clearance(self, points: np.ndarray, yaw: np.ndarray | None = None) -> float:
        pts = np.asarray(points, dtype=float).reshape(-1, 2)
        if pts.size == 0:
            return math.inf
        if yaw is None:
            values = self.clearance(pts)
        else:
            values = self.clearance_poses(pts, yaw)
        return float(np.min(values))


def _densify(points: np.ndarray, spacing: float) -> np.ndarray:
    if len(points) < 2:
        return points
    delta = np.diff(points, axis=0)
    gap = np.linalg.norm(delta, axis=1)
    step = max(float(spacing), 1.0e-3)
    counts = np.maximum(1, np.ceil(gap / step).astype(int))
    pieces = [points[:1]]
    for start, finish, count in zip(points[:-1], points[1:], counts):
        grid = np.linspace(0.0, 1.0, int(count) + 1)[1:, None]
        pieces.append(start + (finish - start) * grid)
    return np.vstack(pieces)


def halfspaces_from_box(lower: np.ndarray, upper: np.ndarray) -> dict[str, list]:
    """Axis-aligned box as ``A x <= b``."""

    dim = int(len(lower))
    eye = np.eye(dim)
    matrix = np.vstack((eye, -eye))
    bound = np.concatenate((np.asarray(upper, dtype=float), -np.asarray(lower, dtype=float)))
    return {"A": matrix.tolist(), "b": bound.tolist()}
