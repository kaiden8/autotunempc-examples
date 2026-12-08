"""SE(2) Hybrid A* for ground and marine plants.

The search expands the plant's own discrete step. A coarse Dijkstra distance
field keeps the search from driving into a buoy, and a Dubins or Reeds-Shepp
shot finishes on the exact goal pose. The curve is then timed with a
forward-backward speed pass and replayed through the discrete model.
"""

from __future__ import annotations

import heapq
import math
import time

import numpy as np

from autotunempc_sample.planner.dynamics import DynamicsModel
from autotunempc_sample.planner.collision import Scene, footprint_circles, footprint_for, halfspaces_from_box
from autotunempc_sample.planner.curves import candidate_curves, sample_dubins
from autotunempc_sample.planner.result import PlanResult


_HEADING_BINS = 24
_MAX_EXPANSIONS = 4000
_RESOLUTION = 0.30


class SearchFidelity:
    """Grid resolution, heading bins, and expansion cap for Hybrid A*."""

    def __init__(self, name: str, resolution: float, heading_bins: int, max_expansions: int) -> None:
        self.name = name
        self.resolution = float(resolution)
        self.heading_bins = int(heading_bins)
        self.max_expansions = int(max_expansions)


def fidelity_preset(name: str | None) -> SearchFidelity:
    """``fast`` keeps open water quick. ``high_fidelity`` tightens the lattice."""

    if name in (None, "", "fast"):
        return SearchFidelity("fast", _RESOLUTION, _HEADING_BINS, _MAX_EXPANSIONS)
    if name == "high_fidelity":
        return SearchFidelity("high_fidelity", 0.15, 48, 20000)
    raise ValueError(f"unknown planner fidelity {name}")


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _plant(model: DynamicsModel) -> str:
    return type(model).__name__


def _limits(model: DynamicsModel) -> dict:
    lo = np.asarray(model.bounds.input_min, dtype=float).reshape(model.n_input)
    hi = np.asarray(model.bounds.input_max, dtype=float).reshape(model.n_input)
    dlo = np.asarray(model.bounds.slew_min, dtype=float).reshape(model.n_input)
    dhi = np.asarray(model.bounds.slew_max, dtype=float).reshape(model.n_input)
    return {"u_min": lo, "u_max": hi, "du_min": dlo, "du_max": dhi, "dt": float(model.dt)}


def _clamp_slew(command, previous, limits) -> np.ndarray:
    command = np.asarray(command, dtype=float).reshape(-1)
    previous = np.asarray(previous, dtype=float).reshape(-1)
    if command.size == 2:
        out = np.empty(2, dtype=float)
        for index in (0, 1):
            lo = max(float(limits["u_min"][index]), float(previous[index]) + float(limits["du_min"][index]))
            hi = min(float(limits["u_max"][index]), float(previous[index]) + float(limits["du_max"][index]))
            value = float(command[index])
            out[index] = lo if value < lo else hi if value > hi else value
        return out
    lo = np.maximum(limits["u_min"], previous + limits["du_min"])
    hi = np.minimum(limits["u_max"], previous + limits["du_max"])
    return np.clip(command, lo, hi)


def _initial_input(model: DynamicsModel, limits) -> np.ndarray:
    command = np.zeros(model.n_input, dtype=float)
    if _plant(model) == "QuadrotorOuterModel":
        command[2] = float(getattr(model, "gravity", 9.81))
    return np.clip(command, limits["u_min"], limits["u_max"])


def _smooth_speed(forward: float, smoothing: float = 1.0e-3, *, reverse: bool = False) -> float:
    if reverse:
        return float(forward)
    floor = 1.0e-4
    gap = forward - floor
    return 0.5 * (forward + floor + math.sqrt(gap * gap + smoothing * smoothing))


def _numpy_step(model: DynamicsModel, state: np.ndarray, control: np.ndarray) -> np.ndarray:
    """One RK4 step of the same vector field the CasADi model integrates."""

    name = _plant(model)
    dt = float(model.dt)
    control = np.asarray(control, dtype=float)
    reverse = float(model.bounds.input_min[0]) < -1.0e-6

    if name in {"UnicycleKinematicModel", "IcrSkidSteerModel", "AckermannModel"}:
        u0 = float(control[0])
        u1 = float(control[1])
        speed = _smooth_speed(u0, reverse=reverse)
        slip = float(getattr(model, "slip", 0.0))
        wheelbase = float(getattr(model, "wheelbase", 1.0))
        yaw_rate = u1
        lateral = 0.0
        if name == "AckermannModel":
            k_us = float(getattr(model, "understeer_gradient", 0.0) or 0.0)
            yaw_rate = speed * math.tan(u1) / (wheelbase * (1.0 + k_us * speed * speed))
        elif name == "IcrSkidSteerModel":
            lateral = slip * u1
        x = float(state[0])
        y = float(state[1])
        yaw = float(state[2])
        h = 0.5 * dt
        for _ in range(3):
            cosine, sine = math.cos(yaw), math.sin(yaw)
            dx = speed * cosine - lateral * sine
            dy = speed * sine + lateral * cosine
            if _ == 0:
                k1x, k1y, k1w = dx, dy, yaw_rate
                x, y, yaw = float(state[0]) + h * dx, float(state[1]) + h * dy, float(state[2]) + h * yaw_rate
            elif _ == 1:
                k2x, k2y, k2w = dx, dy, yaw_rate
                x, y, yaw = float(state[0]) + h * dx, float(state[1]) + h * dy, float(state[2]) + h * yaw_rate
            else:
                k3x, k3y, k3w = dx, dy, yaw_rate
                x, y, yaw = float(state[0]) + dt * dx, float(state[1]) + dt * dy, float(state[2]) + dt * yaw_rate
        cosine, sine = math.cos(yaw), math.sin(yaw)
        k4x = speed * cosine - lateral * sine
        k4y = speed * sine + lateral * cosine
        out = np.array(state, dtype=float, copy=True)
        scale = dt / 6.0
        out[0] = float(state[0]) + scale * (k1x + 2.0 * k2x + 2.0 * k3x + k4x)
        out[1] = float(state[1]) + scale * (k1y + 2.0 * k2y + 2.0 * k3y + k4y)
        out[2] = float(state[2]) + scale * (k1w + 2.0 * k2w + 2.0 * k3w + yaw_rate)
        return out

    def rhs(point: np.ndarray) -> np.ndarray:
        if name == "UnicycleAccelModel":
            heading = float(point[2])
            speed = float(point[3])
            yaw_rate = float(point[4])
            return np.array([
                speed * math.cos(heading),
                speed * math.sin(heading),
                yaw_rate,
                float(control[0]),
                float(control[1]),
            ])
        if name == "MarineUSVModel":
            heading = float(point[2])
            surge = float(point[3])
            sway = float(point[4])
            yaw_rate = float(point[5])
            cosine, sine = math.cos(heading), math.sin(heading)
            mass_u = float(model.mass + model.added_surge)
            mass_v = float(model.mass + model.added_sway)
            inertia = float(model.inertia + model.added_yaw)
            east = surge * cosine - sway * sine
            north = surge * sine + sway * cosine
            surge_dot = (
                float(control[0]) - float(model.drag_surge) * math.sqrt(surge * surge + 1.0e-8) * surge
                + mass_v * sway * yaw_rate
            ) / mass_u
            sway_dot = (
                -float(model.drag_sway) * math.sqrt(sway * sway + 1.0e-8) * sway
                - mass_u * surge * yaw_rate
            ) / mass_v
            yaw_dot = (
                float(control[1]) - float(model.drag_yaw) * math.sqrt(yaw_rate * yaw_rate + 1.0e-8) * yaw_rate
            ) / inertia
            return np.array([east, north, yaw_rate, surge_dot, sway_dot, yaw_dot])
        raise ValueError(f"no SE(2) step for {name}")

    point = np.asarray(state, dtype=float).copy()
    k1 = rhs(point)
    k2 = rhs(point + 0.5 * dt * k1)
    k3 = rhs(point + 0.5 * dt * k2)
    k4 = rhs(point + dt * k3)
    return point + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def _turning_radius(model: DynamicsModel, limits) -> float:
    name = _plant(model)
    if name == "AckermannModel":
        steer = max(abs(float(limits["u_min"][1])), abs(float(limits["u_max"][1])), 0.2)
        return max(0.28, float(model.wheelbase) / math.tan(min(steer, 1.15)))
    if name == "MarineUSVModel":
        return 1.7
    yaw = max(abs(float(limits["u_min"][1])), abs(float(limits["u_max"][1])), 0.4)
    cruise = min(0.65, max(0.35, 0.55 * float(limits["u_max"][0])))
    return max(0.45, cruise / yaw)


def _allow_reverse(model: DynamicsModel, limits) -> bool:
    return float(limits["u_min"][0]) < -1.0e-6


def _pose_close(state, goal, position_tol: float, heading_tol: float) -> bool:
    dist = math.hypot(float(state[0] - goal[0]), float(state[1] - goal[1]))
    heading = abs(_wrap(float(state[2] - goal[2])))
    return dist <= position_tol and heading <= heading_tol


def _tolerances(model: DynamicsModel) -> tuple[float, float]:
    if _plant(model) == "MarineUSVModel":
        return 0.32, 0.28
    return 0.28, 0.40


class _Dynamics:
    def __init__(self, model: DynamicsModel) -> None:
        self.model = model
        self.limits = _limits(model)
        self.disturbance = np.zeros(model.n_disturbance, dtype=float)
        self._use_numpy = _plant(model) in {
            "UnicycleKinematicModel",
            "UnicycleAccelModel",
            "IcrSkidSteerModel",
            "AckermannModel",
            "MarineUSVModel",
        } and not (_plant(model) == "AckermannModel" and int(model.n_state) != 3)

    def step(self, state, command, previous):
        applied = _clamp_slew(command, previous, self.limits)
        if self._use_numpy:
            nxt = _numpy_step(self.model, state, applied)
        else:
            nxt = np.asarray(
                self.model.step(state, applied, self.disturbance), dtype=float
            ).reshape(self.model.n_state)
        return applied, nxt

    def replay(self, state, commands) -> np.ndarray:
        rows = [np.asarray(state, dtype=float).copy()]
        current = rows[0]
        for command in commands:
            current = np.asarray(
                self.model.step(current, command, self.disturbance), dtype=float
            ).reshape(self.model.n_state)
            rows.append(current)
        return np.vstack(rows)


def _primitives(model: DynamicsModel, limits) -> list[np.ndarray]:
    name = _plant(model)
    lo, hi = limits["u_min"], limits["u_max"]
    if name == "AckermannModel":
        speed = max(float(hi[0]) * 0.65, float(lo[0]), 0.35)
        slow = max(float(lo[0]), 0.45 * speed)
        steer = float(max(abs(lo[1]), abs(hi[1])))
        values = [
            (speed, 0.0),
            (speed, 0.45 * steer),
            (speed, -0.45 * steer),
            (slow, steer),
            (slow, -steer),
            (speed, 0.2 * steer),
            (speed, -0.2 * steer),
        ]
        if float(lo[0]) < -1.0e-6:
            back = max(float(lo[0]), -0.6)
            values.extend(((back, 0.0), (back, 0.6 * steer), (back, -0.6 * steer)))
    elif name == "UnicycleAccelModel":
        a_v = min(0.8 * float(hi[0]), 0.9)
        a_w = min(0.6 * min(abs(float(lo[1])), abs(float(hi[1]))), 2.0)
        values = [
            (a_v, 0.0),
            (0.0, 0.0),
            (a_v, a_w),
            (a_v, -a_w),
            (0.0, a_w),
            (0.0, -a_w),
            (-0.5 * a_v, 0.0),
        ]
    elif name == "MarineUSVModel":
        thrust = min(8.0, float(hi[0]))
        torque = min(abs(float(hi[1])), abs(float(lo[1])), 2.5)
        values = [
            (thrust, 0.0),
            (thrust, torque),
            (thrust, -torque),
        ]
    else:
        speed = min(float(hi[0]), max(0.55, 0.6 * float(hi[0])))
        slow = max(float(lo[0]), 0.4 * speed)
        yaw = min(abs(float(hi[1])), abs(float(lo[1])))
        values = [
            (speed, 0.0),
            (speed, 0.45 * yaw),
            (speed, -0.45 * yaw),
            (slow, yaw),
            (slow, -yaw),
            (speed, 0.2 * yaw),
            (speed, -0.2 * yaw),
        ]
    return [np.asarray(value, dtype=float) for value in values]


def _primitive_steps(model: DynamicsModel, limits) -> int:
    dt = max(float(model.dt), 1.0e-3)
    speed = max(0.35, min(0.8, float(limits["u_max"][0]) if _plant(model) != "MarineUSVModel" else 0.55))
    reach = 0.85 if _plant(model) == "MarineUSVModel" else 0.45
    return int(max(2, min(8, round(reach / (speed * dt)))))


def _distance_field(scene: Scene, goal_xy, points: np.ndarray, resolution: float | None = None) -> tuple[np.ndarray, np.ndarray, float]:
    margin = 3.5
    lo = np.min(points, axis=0) - margin
    hi = np.max(points, axis=0) + margin
    res = _RESOLUTION if resolution is None else float(resolution)
    width = int(max(4, math.ceil((hi[0] - lo[0]) / res)))
    height = int(max(4, math.ceil((hi[1] - lo[1]) / res)))
    blocked = np.zeros((height, width), dtype=bool)
    xs = lo[0] + (np.arange(width) + 0.5) * res
    ys = lo[1] + (np.arange(height) + 0.5) * res
    grid_x, grid_y = np.meshgrid(xs, ys)
    samples = np.column_stack((grid_x.ravel(), grid_y.ravel()))
    if scene.esdf is not None:
        blocked.ravel()[:] = scene._esdf_lookup(samples) < 0.0
    else:
        blocked.ravel()[:] = scene.hits(samples)
    gx = int(np.clip(math.floor((goal_xy[0] - lo[0]) / res), 0, width - 1))
    gy = int(np.clip(math.floor((goal_xy[1] - lo[1]) / res), 0, height - 1))
    if blocked[gy, gx]:
        free = np.argwhere(~blocked)
        if free.size == 0:
            field = np.full((height, width), np.inf)
            return field, lo, res
        nearest = free[np.argmin(np.sum((free - np.array([gy, gx])) ** 2, axis=1))]
        gy, gx = int(nearest[0]), int(nearest[1])
    field = np.full((height, width), np.inf)
    field[gy, gx] = 0.0
    heap = [(0.0, gx, gy)]
    steps = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)))
    while heap:
        dist, x, y = heapq.heappop(heap)
        if dist > field[y, x]:
            continue
        for dx, dy, scale in steps:
            nx, ny = x + dx, y + dy
            if nx < 0 or ny < 0 or nx >= width or ny >= height or blocked[ny, nx]:
                continue
            nxt = dist + scale * res
            if nxt < field[ny, nx]:
                field[ny, nx] = nxt
                heapq.heappush(heap, (nxt, nx, ny))
    return field, lo, res


def _heuristic(field, origin, res, xy) -> float:
    ix = int(math.floor((float(xy[0]) - origin[0]) / res))
    iy = int(math.floor((float(xy[1]) - origin[1]) / res))
    if iy < 0 or ix < 0 or iy >= field.shape[0] or ix >= field.shape[1]:
        return math.hypot(float(xy[0]), float(xy[1]))
    value = float(field[iy, ix])
    return value if math.isfinite(value) else 1.0e3


def _heading_bin(yaw: float, bins: int | None = None) -> int:
    count = _HEADING_BINS if bins is None else int(bins)
    scale = count / (2.0 * math.pi)
    return int(round(_wrap(yaw) * scale)) % count


def _cell(xy, origin, res) -> tuple[int, int]:
    return (
        int(math.floor((float(xy[0]) - origin[0]) / res)),
        int(math.floor((float(xy[1]) - origin[1]) / res)),
    )


def _chord_frame(start, goal) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    origin = np.asarray(start[:2], dtype=float)
    delta = np.asarray(goal[:2], dtype=float) - origin
    norm = float(np.linalg.norm(delta))
    if norm < 1.0e-6:
        yaw = float(start[2]) if len(start) > 2 else 0.0
        forward = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)
    else:
        forward = delta / norm
    left = np.array([-forward[1], forward[0]], dtype=float)
    return origin, forward, left, norm


def _dubins_loops(piece: np.ndarray | None, begin_xy, finish_xy) -> bool:
    """True when a Dubins segment wraps into an excessive 360-degree loop."""

    if piece is None or len(piece) < 2:
        return True
    length = float(np.sum(np.linalg.norm(np.diff(piece[:, :2], axis=0), axis=1)))
    direct = math.hypot(float(finish_xy[0] - begin_xy[0]), float(finish_xy[1] - begin_xy[1]))
    turn = float(np.sum(np.abs(np.diff(np.unwrap(piece[:, 2])))))
    return length > max(2.2 * direct + 1.4, 2.0) or turn > 4.2


def _slalom(start, goal, scene: Scene, radius: float) -> np.ndarray | None:
    if scene.centers.size == 0 or len(scene.centers) > 6:
        return None
    origin, forward, left, chord_len = _chord_frame(start, goal)
    chord_yaw = math.atan2(float(forward[1]), float(forward[0]))
    rel = scene.centers - origin
    along = rel @ forward
    across = rel @ left
    order = np.argsort(along)
    radii_to_try = (radius, max(0.32, 0.80 * radius))
    for try_radius in radii_to_try:
        pose = np.asarray(start, dtype=float)
        pieces = []
        ok = True
        for pos_idx, index in enumerate(order):
            center = scene.centers[index]
            avoid_r = float(scene.avoid_radii[index]) if scene.avoid_radii.size else float(scene.radii[index])
            if scene.corridor_half is not None:
                c_lat = float(np.dot(center - scene.corridor_origin, scene.corridor_side))
                room_hi = scene.corridor_half - c_lat
                room_lo = scene.corridor_half + c_lat
                side_vec = scene.corridor_side
                if room_hi >= room_lo:
                    sign = 1.0
                    room = room_hi
                else:
                    sign = -1.0
                    room = room_lo
                if room <= avoid_r + 0.02:
                    ok = False
                    break
                # Center the via point in the open gap and keep heading parallel to the corridor walls.
                keep = min(avoid_r + 0.22, 0.5 * (avoid_r + room))
                via = center + sign * side_vec * keep
                heading = math.atan2(float(-side_vec[0]), float(side_vec[1]))
                if abs(_wrap(heading - chord_yaw)) > math.pi * 0.5:
                    heading = _wrap(heading + math.pi)
            else:
                keep = avoid_r + 0.22
                sign = 1.0 if float(across[index]) < 0.0 else -1.0
                via = center + sign * left * keep
                # Align via heading smoothly with the chord (nudged slightly toward goal).
                to_goal = math.atan2(float(goal[1] - via[1]), float(goal[0] - via[0]))
                delta_yaw = _wrap(to_goal - chord_yaw)
                heading = _wrap(chord_yaw + float(np.clip(0.35 * delta_yaw, -0.35, 0.35)))
            piece = sample_dubins(pose, (float(via[0]), float(via[1]), heading), try_radius, 0.12)
            if _dubins_loops(piece, pose[:2], via) or not scene.path_clear(piece[:, :2]):
                ok = False
                break
            pieces.append(piece if not pieces else piece[1:])
            pose = piece[-1, :3]
        if not ok:
            continue
        last = sample_dubins(pose, goal, try_radius, 0.12)
        if _dubins_loops(last, pose[:2], goal[:2]) or not scene.path_clear(last[:, :2]):
            continue
        pieces.append(last[1:] if pieces else last)
        return np.vstack(pieces)
    return None


def _channel(start, goal, scene: Scene, radius: float) -> list[np.ndarray]:
    """Straight through the gap beside an obstacle, then a short turn back to the pose."""

    if scene.centers.size == 0 or len(scene.centers) > 5:
        return []
    heading = float(goal[2])
    forward = np.array([math.cos(heading), math.sin(heading)])
    side = np.array([-math.sin(heading), math.cos(heading)])
    found = []
    for idx, (center, keep) in enumerate(zip(scene.centers, scene.radii)):
        avoid_r = float(scene.avoid_radii[idx]) if scene.avoid_radii.size else float(keep)
        for pad in (0.16, 0.08):
            for sign in (1.0, -1.0):
                line = center + sign * side * (avoid_r + pad)
                if scene.corridor_half is not None:
                    lateral = abs(float(np.dot(line - scene.corridor_origin, scene.corridor_side)))
                    if lateral > scene.corridor_half - 0.03:
                        continue
                span = avoid_r + 0.35
                entry = line - forward * span
                exit_point = line + forward * span
                poses = (
                    np.asarray(start, dtype=float),
                    np.array([entry[0], entry[1], heading]),
                    np.array([exit_point[0], exit_point[1], heading]),
                    np.asarray(goal, dtype=float),
                )
                pieces = []
                ok = True
                for begin, finish in zip(poses[:-1], poses[1:]):
                    piece = sample_dubins(begin, finish, radius, 0.10)
                    if _dubins_loops(piece, begin[:2], finish[:2]) or not scene.path_clear(piece[:, :2]):
                        ok = False
                        break
                    pieces.append(piece)
                if ok:
                    found.append(np.vstack([pieces[0]] + [piece[1:] for piece in pieces[1:]]))
            if found:
                break
    return found


def _via_curves(start, goal, scene: Scene, radius: float, allow_reverse: bool) -> list[np.ndarray]:
    curves = []
    direct = candidate_curves(start, goal, radius, allow_reverse=allow_reverse, spacing=0.12)
    for curve in direct:
        if scene.path_clear(curve[:, :2]):
            curves.append(curve)
    if scene.centers.size == 0:
        return curves
    # Dense obstacle walls (e.g. U-shape traps, enclosed headlands) belong in Hybrid A*.
    if len(scene.centers) > 6:
        return curves
    slalom = _slalom(start, goal, scene, radius)
    if slalom is not None:
        curves.append(slalom)
    curves.extend(_channel(start, goal, scene, max(0.3, 0.75 * radius)))
    direction = np.asarray(goal[:2], dtype=float) - np.asarray(start[:2], dtype=float)
    norm = float(np.linalg.norm(direction))
    if norm < 1.0e-6:
        return curves
    chord_yaw = math.atan2(float(direction[1]), float(direction[0]))
    perp = np.array([-direction[1], direction[0]]) / norm
    for idx, (center, keep) in enumerate(zip(scene.centers, scene.radii)):
        avoid_r = float(scene.avoid_radii[idx]) if scene.avoid_radii.size else float(keep)
        for sign in (1.0, -1.0):
            added = False
            for extra in (0.24, 0.45, 0.80):
                via = center + sign * perp * (avoid_r + extra)
                if scene.corridor_half is not None:
                    lateral = abs(float(np.dot(via - scene.corridor_origin, scene.corridor_side)))
                    if lateral > scene.corridor_half - 0.03:
                        continue
                in_yaw = math.atan2(float(via[1] - start[1]), float(via[0] - start[0]))
                out_yaw = math.atan2(float(goal[1] - via[1]), float(goal[0] - via[0]))
                mid_yaw = _wrap(in_yaw + 0.5 * _wrap(out_yaw - in_yaw))
                for try_radius in (radius, max(0.32, 0.68 * radius)):
                    for via_yaw in (chord_yaw, mid_yaw):
                        first = sample_dubins(start, (float(via[0]), float(via[1]), via_yaw), try_radius, 0.12)
                        second = sample_dubins((float(via[0]), float(via[1]), via_yaw), goal, try_radius, 0.12)
                        if _dubins_loops(first, start[:2], via) or _dubins_loops(second, via, goal[:2]):
                            continue
                        curve = np.vstack((first, second[1:]))
                        if scene.path_clear(curve[:, :2]):
                            curves.append(curve)
                            added = True
                            break
                    if added:
                        break
                if added:
                    break
            if added:
                continue
    return curves


def _topp(
    samples: np.ndarray,
    speed_cap: np.ndarray,
    accel: float,
    *,
    start_speed: float = 0.55,
    end_speed: float = 0.24,
) -> np.ndarray:
    count = len(samples)
    if count == 0:
        return speed_cap
    gap = np.linalg.norm(np.diff(samples[:, :2], axis=0), axis=1)
    gap = np.maximum(gap, 1.0e-4)
    forward = np.zeros(count)
    forward[0] = min(float(speed_cap[0]), float(start_speed))
    for index, step in enumerate(gap):
        forward[index + 1] = min(float(speed_cap[index + 1]), math.sqrt(forward[index] ** 2 + 2.0 * accel * step))
    backward = np.zeros(count)
    backward[-1] = min(float(speed_cap[-1]), float(end_speed))
    for index in range(count - 2, -1, -1):
        backward[index] = min(float(speed_cap[index]), math.sqrt(backward[index + 1] ** 2 + 2.0 * accel * gap[index]))
    return np.minimum(forward, backward)


def _smooth_curve(curve: np.ndarray, scene: Scene) -> np.ndarray:
    if len(curve) < 4 or scene.centers.size == 0:
        return curve
    keep = [0]
    anchor = 0
    while anchor < len(curve) - 1:
        nxt = len(curve) - 1
        while nxt > anchor + 1 and not scene.path_clear(np.vstack((curve[anchor, :2], curve[nxt, :2]))):
            nxt -= 1
        keep.append(nxt)
        anchor = nxt
    shortened = curve[keep]
    if len(shortened) < 4 or not scene.path_clear(shortened[:, :2]):
        return curve
    try:
        from scipy.interpolate import splprep, splev

        distance = np.concatenate(([0.0], np.cumsum(np.linalg.norm(np.diff(shortened[:, :2], axis=0), axis=1))))
        if distance[-1] < 0.2:
            return curve
        knots = distance / distance[-1]
        spline, _ = splprep(shortened[:, :2].T, u=knots, s=0.02, k=min(3, len(shortened) - 1))
        grid = np.linspace(0.0, 1.0, max(len(curve), 16))
        xs, ys = splev(grid, spline)
        pts = np.column_stack((xs, ys))
        pts[0] = shortened[0, :2]
        pts[-1] = shortened[-1, :2]
        # Never fall back to the sharp polygonal `shortened` — preserve smooth `curve`.
        if not scene.path_clear(pts, 0.06):
            return curve
        if scene.min_clearance(pts) < min(0.12, scene.min_clearance(curve[:, :2]) - 0.01):
            return curve
        if float(np.linalg.norm(pts[-1] - curve[-1, :2])) > 0.2:
            return curve
        yaw = np.arctan2(np.gradient(ys), np.gradient(xs))
        yaw[0] = float(shortened[0, 2])
        yaw[-1] = float(shortened[-1, 2])
        kappa = np.gradient(np.unwrap(yaw)) / np.maximum(np.linalg.norm(np.gradient(pts, axis=0), axis=1), 1.0e-3)
        return np.column_stack((pts, yaw, kappa))
    except Exception:
        return curve


def _track_curve(model, dynamics: _Dynamics, start, goal, curve: np.ndarray, scene: Scene, max_steps: int, speed_scale: float, *, already_smoothed: bool = False):
    if curve is None or len(curve) < 2 or not scene.path_clear(curve[:, :2]):
        return None
    if not already_smoothed:
        curve = _smooth_curve(curve, scene)
    limits = dynamics.limits
    name = _plant(model)
    dt = float(model.dt)
    position_tol, heading_tol = _tolerances(model)
    if name == "MarineUSVModel":
        yaw_cap = 1.1
        accel = 0.45
        cruise_cap = 0.9
    elif name == "UnicycleAccelModel":
        v_max_s = float(model.bounds.state_max[3]) if model.bounds.state_max.size >= 4 else 0.46
        w_max_s = max(
            abs(float(model.bounds.state_min[4])) if model.bounds.state_min.size >= 5 else 1.9,
            abs(float(model.bounds.state_max[4])) if model.bounds.state_max.size >= 5 else 1.9,
            0.4,
        )
        yaw_cap = w_max_s
        accel = max(0.2, float(limits["u_max"][0]))
        cruise_cap = max(0.1, v_max_s)
    elif name == "AckermannModel":
        yaw_cap = max(0.45, float(limits["u_max"][0]) / max(_turning_radius(model, limits), 0.3))
        accel = float(limits["du_max"][0]) / max(dt, 1.0e-3)
        cruise_cap = float(limits["u_max"][0])
    else:
        yaw_cap = max(abs(float(limits["u_min"][1])), abs(float(limits["u_max"][1])), 0.4)
        accel = float(limits["du_max"][0]) / max(dt, 1.0e-3)
        cruise_cap = float(limits["u_max"][0])
    kappa = np.asarray(curve[:, 3], dtype=float)
    cap = np.minimum(cruise_cap, yaw_cap / np.maximum(np.abs(kappa), 0.12))
    cap = np.clip(cap * float(speed_scale), 0.1, cruise_cap)
    if name == "MarineUSVModel":
        speed = _topp(curve, cap, max(0.25, min(accel, 1.2)), start_speed=0.15, end_speed=0.12)
    else:
        speed = _topp(curve, cap, max(0.35, min(accel, 2.0)), start_speed=0.55, end_speed=0.24)
    state = np.asarray(start, dtype=float).copy()
    previous = _initial_input(model, limits)
    states = [state.copy()]
    commands = []
    cursor = 0
    max_offset = float(np.max(np.linalg.norm(scene.offsets, axis=1))) if scene.offsets.size else 0.0
    chord_cushion = max_offset + 2.0 * float(getattr(scene, "esdf_res", 0.05)) + 0.05
    for _ in range(int(max_steps)):
        position = state[:2]
        rest = curve[cursor:, :2]
        local = int(np.argmin(np.sum((rest - position) ** 2, axis=1)))
        if name == "MarineUSVModel" and local > 2 and float(np.linalg.norm(rest[local] - position)) > 0.8:
            local = 2
        cursor = min(len(curve) - 1, cursor + local)
        if name == "MarineUSVModel":
            look = min(len(curve) - 1, cursor + 3)
            target = curve[look, :2]
            path_yaw = float(curve[look, 2])
        else:
            local_kappa = float(np.max(np.abs(kappa[cursor:min(len(kappa), cursor + 5)])))
            rem_pts = len(curve) - 1 - cursor
            if rem_pts <= 2:
                ahead = 1
            elif local_kappa > 0.45 or rem_pts <= 5:
                ahead = 2
            else:
                ahead = 4
            if scene.centers.size and scene.offsets.shape[0] > 1:
                local_clr = float(scene.clearance_poses(position.reshape(1, 2), np.array([float(state[2])]))[0])
                if local_clr < 0.18:
                    ahead = 1
            else:
                local_clr = math.inf
            look = cursor
            # A long look-ahead cuts the corner of a weave and drives into the keep-out.
            pos_center_clr = float(scene._esdf_lookup(position.reshape(1, 2))[0]) if scene.centers.size else math.inf
            if scene.centers.size:
                for extra in range(1, ahead + 1):
                    trial = min(len(curve) - 1, cursor + extra)
                    target_pt = curve[trial, :2]
                    chord_len = float(np.linalg.norm(target_pt - position))
                    if pos_center_clr <= chord_len + chord_cushion:
                        if not scene.path_clear(np.vstack((position, target_pt)), 0.08):
                            break
                    look = trial
            else:
                look = min(len(curve) - 1, cursor + ahead)
            # Interpolate target smoothly along the lookahead segment to eliminate knot-jump sawtooth.
            if cursor < len(curve) - 1 and look < len(curve) - 1 and look > cursor:
                seg0 = curve[cursor + 1, :2] - curve[cursor, :2]
                seg0_sq = float(np.dot(seg0, seg0))
                frac = float(np.clip(np.dot(position - curve[cursor, :2], seg0) / seg0_sq, 0.0, 1.0)) if seg0_sq > 1.0e-8 else 0.0
                cand = (1.0 - frac) * curve[look, :2] + frac * curve[look + 1, :2]
                cand_len = float(np.linalg.norm(cand - position))
                cand_clear = (not scene.centers.size) or (pos_center_clr > cand_len + chord_cushion) or scene.path_clear(np.vstack((position, cand)), 0.08)
                if cand_clear:
                    target = cand
                    path_yaw = _wrap(float(curve[look, 2]) + frac * _wrap(float(curve[look + 1, 2]) - float(curve[look, 2])))
                else:
                    target = curve[look, :2]
                    path_yaw = float(curve[look, 2])
            else:
                target = curve[look, :2]
                path_yaw = float(curve[look, 2])
        bearing = math.atan2(float(target[1] - position[1]), float(target[0] - position[0]))
        goal_dist = math.hypot(float(goal[0] - position[0]), float(goal[1] - position[1]))
        if name == "MarineUSVModel" and goal_dist < 0.5:
            desired_yaw = float(goal[2])
        elif name == "MarineUSVModel" and goal_dist < 2.4:
            desired_yaw = math.atan2(float(goal[1] - position[1]), float(goal[0] - position[0]))
        elif name == "MarineUSVModel":
            desired_yaw = bearing
        elif name in {"UnicycleKinematicModel", "UnicycleAccelModel", "IcrSkidSteerModel"} and cursor >= len(curve) - 2 and goal_dist > 0.08:
            goal_bearing = math.atan2(float(goal[1] - position[1]), float(goal[0] - position[0]))
            blend = float(np.clip((goal_dist - 0.06) / 0.22, 0.0, 1.0))
            if abs(_wrap(goal_bearing - float(state[2]))) > 1.35 and goal_dist < 0.14:
                blend = 0.0
            desired_yaw = _wrap(float(goal[2]) + blend * _wrap(goal_bearing - float(goal[2])))
        elif look != cursor:
            desired_yaw = bearing
        else:
            desired_yaw = path_yaw
        error = _wrap(desired_yaw - float(state[2]))
        if cursor < len(curve) - 1:
            seg = curve[cursor + 1, :2] - curve[cursor, :2]
            seg_sq = float(np.dot(seg, seg))
            alpha = float(np.clip(np.dot(position - curve[cursor, :2], seg) / seg_sq, 0.0, 1.0)) if seg_sq > 1.0e-8 else 0.0
            command_speed = abs((1.0 - alpha) * float(speed[cursor]) + alpha * float(speed[cursor + 1]))
        else:
            command_speed = abs(float(speed[cursor]))
        if name == "MarineUSVModel":
            if abs(error) > 0.6:
                command_speed = min(command_speed, 0.28)
            if goal_dist < 1.3:
                command_speed = min(command_speed, max(0.18, 0.45 * goal_dist))
        else:
            # Smooth heading-error attenuation with a 0.25 rad deadzone so normal curve
            # tracking does not induce speed sawtooth while large errors still slow cleanly.
            eff_err = max(0.0, abs(error) - 0.25)
            align = max(0.0, math.cos(min(math.pi * 0.5, eff_err * 1.15)))
            if scene.centers.size:
                att = 0.15 if abs(error) > 1.2 else (0.20 + 0.80 * align * align)
            else:
                att = 0.22 if abs(error) > 1.2 else (0.30 + 0.70 * align)
            command_speed *= att
            if scene.centers.size and scene.offsets.shape[0] > 1 and local_clr < 0.18:
                command_speed = min(command_speed, 0.55 * cruise_cap)
            if goal_dist < 0.55:
                command_speed = min(command_speed, max(0.22, 1.15 * goal_dist))
        # A reversed Dubins curve stores the nose opposite the direction of travel.
        travel = curve[min(cursor + 1, len(curve) - 1), :2] - curve[cursor, :2]
        if float(np.linalg.norm(travel)) > 1.0e-4:
            motion = math.atan2(float(travel[1]), float(travel[0]))
            if abs(_wrap(motion - float(curve[cursor, 2]))) > 1.2:
                command_speed = -command_speed
        feedforward = float(speed[cursor]) * float(curve[min(cursor, len(curve) - 1), 3])
        if name == "MarineUSVModel":
            surge = float(state[3])
            yaw_rate = float(state[5])
            thrust = float(np.clip(16.0 * (command_speed - surge), limits["u_min"][0], limits["u_max"][0]))
            torque = float(np.clip(3.2 * error - 7.0 * yaw_rate, limits["u_min"][1], limits["u_max"][1]))
            raw = np.array([thrust, torque])
        elif name == "UnicycleAccelModel":
            v_lo_s = float(model.bounds.state_min[3]) if model.bounds.state_min.size >= 4 else 0.0
            v_hi_s = float(model.bounds.state_max[3]) if model.bounds.state_max.size >= 4 else 0.46
            v_des = float(np.clip(command_speed, v_lo_s, v_hi_s))
            w_des = float(np.clip(2.0 * error + feedforward, -yaw_cap, yaw_cap))
            a_v = float(np.clip((v_des - float(state[3])) / max(dt, 1.0e-3), limits["u_min"][0], limits["u_max"][0]))
            a_w = float(np.clip((w_des - float(state[4])) / max(dt, 1.0e-3), limits["u_min"][1], limits["u_max"][1]))
            raw = np.array([a_v, a_w])
        elif name == "AckermannModel":
            yaw_rate = float(np.clip(1.6 * error + 0.8 * feedforward, -yaw_cap, yaw_cap))
            k_us = float(getattr(model, "understeer_gradient", 0.0) or 0.0)
            v_eff = max(command_speed, 0.25)
            steer = math.atan2(yaw_rate * float(model.wheelbase) * (1.0 + k_us * v_eff * v_eff), v_eff)
            raw = np.array([max(float(limits["u_min"][0]), command_speed), steer])
        else:
            yaw_rate = float(np.clip(2.0 * error + feedforward, -yaw_cap, yaw_cap))
            raw = np.array([max(float(limits["u_min"][0]), command_speed), yaw_rate])
        applied, nxt = dynamics.step(state, raw, previous)
        # Heading matters for a capsule. scene.hits assumes yaw 0 and rejects a clear Ackermann pose.
        def _blocked(pose: np.ndarray) -> bool:
            return bool(scene.hits_poses(pose[:2].reshape(1, 2), np.array([float(pose[2])]))[0])

        if _blocked(nxt):
            if name == "MarineUSVModel":
                return None
            # Stop and square up on the curve instead of entering the keep-out.
            if name == "UnicycleAccelModel":
                w_des = float(np.clip(2.4 * error, -yaw_cap, yaw_cap))
                raw = np.array([
                    float(np.clip(-float(state[3]) / max(dt, 1.0e-3), limits["u_min"][0], limits["u_max"][0])),
                    float(np.clip((w_des - float(state[4])) / max(dt, 1.0e-3), limits["u_min"][1], limits["u_max"][1])),
                ])
            elif name == "AckermannModel":
                steer = math.atan2(float(np.clip(2.2 * error, -yaw_cap, yaw_cap)) * float(model.wheelbase), 0.25)
                raw = np.array([0.0, steer])
            else:
                raw = np.array([0.0, float(np.clip(2.4 * error, -yaw_cap, yaw_cap))])
            applied, nxt = dynamics.step(state, raw, previous)
            if _blocked(nxt):
                return None
        commands.append(applied)
        states.append(nxt)
        previous = applied
        state = nxt
        if cursor >= len(curve) - 2 and _pose_close(state, goal, position_tol, heading_tol):
            if name not in {"UnicycleKinematicModel", "UnicycleAccelModel", "IcrSkidSteerModel", "AckermannModel"}:
                break
            curr_dist = math.hypot(float(goal[0] - state[0]), float(goal[1] - state[1]))
            curr_yaw = abs(_wrap(float(goal[2] - state[2])))
            if name == "AckermannModel":
                if curr_dist <= 0.10 and curr_yaw <= 0.08:
                    break
            elif curr_dist <= 0.06 and curr_yaw <= 0.12:
                break
            prev_dist = math.hypot(float(goal[0] - states[-2][0]), float(goal[1] - states[-2][1]))
            if curr_dist > prev_dist + 1.0e-3:
                if name != "AckermannModel" or curr_yaw <= 0.12:
                    states.pop()
                    commands.pop()
                    state = states[-1]
                    break
    if not _pose_close(state, goal, position_tol, heading_tol):
        return None
    return np.vstack(states), np.vstack(commands)


def _curvature_smooth(curve: np.ndarray, scene: Scene) -> np.ndarray:
    """Fast vectorized Laplacian + ESDF-push smoother (no finite-diff L-BFGS-B)."""

    if curve is None or len(curve) < 8 or scene.centers.size == 0:
        return curve
    points = np.asarray(curve[:, :2], dtype=float)
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    distance = np.concatenate(([0.0], np.cumsum(gaps)))
    total_len = float(distance[-1])
    if total_len < 0.4:
        return curve
    count = int(min(44, max(12, round(total_len / 0.14))))
    grid = np.linspace(0.0, total_len, count)
    base = np.column_stack((np.interp(grid, distance, points[:, 0]), np.interp(grid, distance, points[:, 1])))
    moved = base.copy()
    safe_band = 0.14
    eps = 0.06
    for _ in range(14):
        lap = 0.5 * (moved[:-2] + moved[2:]) - moved[1:-1]
        moved[1:-1] += 0.28 * lap
        step = np.gradient(moved, axis=0)
        yaw = np.arctan2(step[:, 1], step[:, 0])
        gap = scene.clearance_poses(moved, yaw)
        close = gap[1:-1] < safe_band
        if np.any(close):
            idx = np.nonzero(close)[0] + 1
            pts = moved[idx]
            gx = (
                scene._esdf_lookup(pts + np.array([eps, 0.0]))
                - scene._esdf_lookup(pts - np.array([eps, 0.0]))
            ) / (2.0 * eps)
            gy = (
                scene._esdf_lookup(pts + np.array([0.0, eps]))
                - scene._esdf_lookup(pts - np.array([0.0, eps]))
            ) / (2.0 * eps)
            gnorm = np.hypot(gx, gy)
            valid = gnorm > 1.0e-5
            push = np.minimum(0.08, safe_band - gap[idx])
            if np.any(valid):
                moved[idx[valid], 0] += push[valid] * (gx[valid] / gnorm[valid])
                moved[idx[valid], 1] += push[valid] * (gy[valid] / gnorm[valid])
        # Keep displacement bounded relative to original curve.
        shift = moved[1:-1] - base[1:-1]
        shift_norm = np.linalg.norm(shift, axis=1)
        over = shift_norm > 0.35
        if np.any(over):
            moved[1:-1][over] = base[1:-1][over] + shift[over] * (0.35 / shift_norm[over, None])
    step = np.gradient(moved, axis=0)
    ds = np.maximum(np.linalg.norm(step, axis=1), 1.0e-3)
    yaw = np.arctan2(step[:, 1], step[:, 0])
    yaw[0] = float(curve[0, 2])
    yaw[-1] = float(curve[-1, 2])
    kappa = np.gradient(np.unwrap(yaw)) / ds
    smoothed = np.column_stack((moved, yaw, kappa))
    if not scene.path_clear(smoothed[:, :2], 0.10):
        return curve
    if scene.min_clearance(smoothed[:, :2]) < min(0.14, scene.min_clearance(curve[:, :2]) - 0.01):
        return curve
    return smoothed


def _replay_commands(model, dynamics, start, commands) -> np.ndarray:
    values = np.asarray(commands, dtype=float)
    if values.ndim == 1:
        values = values.reshape(1, -1)
    state = np.asarray(start, dtype=float).copy()
    rows = [state.copy()]
    if values.size and np.any(values[:, 0] < -1.0e-6):
        for command in values:
            state = _numpy_step(model, state, command)
            rows.append(state.copy())
        return np.vstack(rows)
    return dynamics.replay(start, values)


def _weaves(curve: np.ndarray, scene: Scene) -> bool:
    """True when successive obstacles are passed on opposite sides (rotation-invariant)."""

    if scene.centers.size < 2 or len(curve) < 2:
        return False
    origin, forward, left, _ = _chord_frame(curve[0], curve[-1])
    rel_obs = scene.centers - origin
    obs_along = rel_obs @ forward
    obs_across = rel_obs @ left
    rel_curve = curve[:, :2] - origin
    curve_along = rel_curve @ forward
    curve_across = rel_curve @ left
    signs = []
    for idx in np.argsort(obs_along):
        nearest = int(np.argmin(np.abs(curve_along - float(obs_along[idx]))))
        signs.append(float(np.sign(float(curve_across[nearest]) - float(obs_across[idx]))))
    return any(left_s * right_s < 0.0 for left_s, right_s in zip(signs, signs[1:]))


def _try_curves(model, dynamics, start, goal, scene, curves, max_steps: int, deadline: float | None = None):
    usable = [curve for curve in curves if scene.min_clearance(curve[:, :2]) > 0.10]
    if not usable:
        usable = list(curves)

    def _score(curve: np.ndarray) -> float:
        length = float(np.sum(np.linalg.norm(np.diff(curve[:, :2], axis=0), axis=1)))
        turn = float(np.sum(np.abs(np.diff(np.unwrap(curve[:, 2]))))) if len(curve) > 1 else 0.0
        return length + 0.30 * turn

    # One weave, then the two shortest/smoothest clear curves.
    ordered = [curve for curve in curves if _weaves(curve, scene)][:1]
    for candidate in sorted(usable, key=_score):
        if len(ordered) >= 3:
            break
        if all(candidate is not existing for existing in ordered):
            ordered.append(candidate)
    forward = np.array([math.cos(float(start[2])), math.sin(float(start[2]))])
    delta = np.asarray(goal[:2], dtype=float) - np.asarray(start[:2], dtype=float)
    distance = float(np.linalg.norm(delta))
    behind = distance > 0.4 and float(np.dot(delta, forward)) < -0.5 * distance
    allow_reverse = _allow_reverse(model, dynamics.limits)
    for curve in ordered:
        if deadline is not None and time.perf_counter() >= deadline:
            break
        smoothed = _curvature_smooth(curve, scene) if scene.centers.size else curve
        candidates = [smoothed]
        if smoothed is not curve:
            candidates.append(curve)
        for candidate in candidates:
            if deadline is not None and time.perf_counter() >= deadline:
                break
            if candidate is None or len(candidate) < 2 or not scene.path_clear(candidate[:, :2]):
                continue
            prepared = _smooth_curve(candidate, scene)
            for scale in (1.0, 0.7, 0.5):
                if deadline is not None and time.perf_counter() >= deadline:
                    break
                tracked = _track_curve(
                    model, dynamics, start, goal, prepared, scene, max_steps, scale, already_smoothed=True
                )
                if tracked is None:
                    continue
                states, commands = tracked
                if scene.min_clearance(states[:, :2], states[:, 2]) < 0.02:
                    continue
                # A goal behind the nose should back up. A forward U-turn is not that dock.
                if behind and allow_reverse and float(np.min(commands[:, 0])) >= -0.05:
                    continue
                return tracked
    return None


def _home_to_goal(model, dynamics, state, goal, scene, previous, position_tol, heading_tol):
    limits = dynamics.limits
    name = _plant(model)
    current = np.asarray(state, dtype=float).copy()
    prev = np.asarray(previous, dtype=float).copy()
    extra = []
    for _ in range(48):
        if _pose_close(current, goal, position_tol, heading_tol):
            return extra
        dist = math.hypot(float(current[0] - goal[0]), float(current[1] - goal[1]))
        bearing = math.atan2(float(goal[1] - current[1]), float(goal[0] - current[0]))
        desired = float(goal[2]) if dist < 0.45 else bearing
        error = _wrap(desired - float(current[2]))
        if name == "MarineUSVModel":
            speed = 0.0 if abs(error) > 0.7 else min(0.55, max(0.12, 0.8 * dist))
            raw = np.array([
                float(np.clip(14.0 * (speed - current[3]), limits["u_min"][0], limits["u_max"][0])),
                float(np.clip(3.5 * error - 6.0 * current[5], limits["u_min"][1], limits["u_max"][1])),
            ])
        else:
            raw = np.array([
                0.0 if abs(error) > 0.6 else min(float(limits["u_max"][0]), max(float(limits["u_min"][0]), 0.5 * dist)),
                float(np.clip(1.8 * error, limits["u_min"][1], limits["u_max"][1])),
            ])
        applied, nxt = dynamics.step(current, raw, prev)
        if bool(scene.hits_poses(nxt[:2].reshape(1, 2), np.array([nxt[2]]), margin=0.08)[0]):
            return None
        extra.append(applied)
        prev = applied
        current = nxt
    return extra if _pose_close(current, goal, position_tol, heading_tol) else None


def _finish_pivot_approach(model, dynamics, state, goal, scene: Scene, max_extra: int, previous=None) -> list[np.ndarray]:
    """Close residual XY offset and square up heading for pivot-capable ground robots."""

    if _plant(model) not in {"UnicycleKinematicModel", "IcrSkidSteerModel"}:
        return []
    limits = dynamics.limits
    dt = max(float(model.dt), 1.0e-3)
    current = np.asarray(state, dtype=float).copy()
    if previous is None:
        previous = np.clip(np.zeros(model.n_input), limits["u_min"], limits["u_max"])
    else:
        previous = np.asarray(previous, dtype=float).reshape(model.n_input).copy()
    extra = []
    aligning = False
    for _ in range(min(30, max(0, int(max_extra)))):
        dist = math.hypot(float(goal[0] - current[0]), float(goal[1] - current[1]))
        yaw_err = _wrap(float(goal[2]) - float(current[2]))
        if dist <= 0.04:
            aligning = True
        if aligning:
            if abs(yaw_err) <= 0.04:
                break
            raw = np.array([0.0, float(np.clip(2.8 * yaw_err, limits["u_min"][1], limits["u_max"][1]))])
        else:
            bearing = math.atan2(float(goal[1] - current[1]), float(goal[0] - current[0]))
            err = _wrap(bearing - float(current[2]))
            if dist <= 0.08 and abs(err) > 1.2:
                aligning = True
                raw = np.array([0.0, float(np.clip(2.8 * yaw_err, limits["u_min"][1], limits["u_max"][1]))])
            else:
                if abs(err) > 0.50:
                    speed = 0.0
                else:
                    raw_speed = min(dist / dt, max(0.18, 2.0 * dist)) * max(0.30, math.cos(err))
                    speed = min(float(limits["u_max"][0]), raw_speed)
                yaw_rate = float(np.clip(2.8 * err, limits["u_min"][1], limits["u_max"][1]))
                raw = np.array([max(float(limits["u_min"][0]), speed), yaw_rate])
        raw = np.clip(raw, previous + limits["du_min"], previous + limits["du_max"])
        raw = np.clip(raw, limits["u_min"], limits["u_max"])
        applied, nxt = dynamics.step(current, raw, previous)
        if bool(scene.hits_poses(nxt[:2].reshape(1, 2), np.array([float(nxt[2])]))[0]):
            break
        extra.append(applied)
        previous = applied
        current = nxt
    return extra


def _smooth_hybrid_commands(model, dynamics, start, goal, commands, scene: Scene, position_tol: float, heading_tol: float):
    """Smooth piecewise-constant Hybrid A* primitives while preserving clearance and goal arrival."""

    if _plant(model) == "MarineUSVModel" or len(commands) < 8:
        return None
    arr = np.asarray(commands, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < 8:
        return None
    # First try re-tracking the Hybrid A* centerline with smooth TOPP speed profiling.
    raw_replay = _replay_commands(model, dynamics, start, arr)
    if len(raw_replay) >= 8 and not scene.moving:
        step_xy = np.gradient(raw_replay[:, :2], axis=0)
        ds = np.maximum(np.linalg.norm(step_xy, axis=1), 1.0e-3)
        yaw = np.asarray(raw_replay[:, 2], dtype=float)
        kappa = np.gradient(np.unwrap(yaw)) / ds
        hybrid_curve = np.column_stack((raw_replay[:, :2], yaw, kappa))
        smoothed_curve = _curvature_smooth(hybrid_curve, scene)
        tracked = _track_curve(model, dynamics, start, goal, smoothed_curve, scene, max(len(arr) + 20, 140), 1.0)
        if tracked is not None:
            t_states, t_cmds = tracked
            if scene.min_clearance(t_states[:, :2], t_states[:, 2]) >= 0.0 and _pose_close(t_states[-1], goal, position_tol, heading_tol):
                return t_states, list(t_cmds)
    # Fallback: try progressively stronger zero-phase smoothing passes, accepting the smoothest feasible one.
    limits = dynamics.limits
    for passes in (10, 6, 3):
        smoothed = arr.copy()
        for _ in range(passes):
            nxt = smoothed.copy()
            nxt[1:-1] = 0.25 * smoothed[:-2] + 0.50 * smoothed[1:-1] + 0.25 * smoothed[2:]
            smoothed = nxt
        state = np.asarray(start, dtype=float).copy()
        prev = _initial_input(model, limits)
        applied_list = []
        states = [state.copy()]
        for cmd in smoothed:
            applied, state = dynamics.step(state, cmd, prev)
            applied_list.append(applied)
            states.append(state.copy())
            prev = applied
        replayed = np.vstack(states)
        if scene.moving:
            times = np.arange(len(replayed)) * float(model.dt)
            if float(np.min(scene.clearance_timed(replayed[:, :2], replayed[:, 2], times))) < 0.0:
                continue
        elif scene.min_clearance(replayed[:, :2], replayed[:, 2]) < 0.0:
            continue
        if not _pose_close(replayed[-1], goal, position_tol, heading_tol):
            continue
        return replayed, applied_list
    return None


def _align_commands(model, dynamics, state, goal, scene: Scene, position_tol: float, heading_tol: float, previous=None) -> list[np.ndarray]:
    """Bleed speed and square the heading once the hull is already on the mark."""

    limits = dynamics.limits
    name = _plant(model)
    current = np.asarray(state, dtype=float).copy()
    if previous is None:
        previous = np.clip(np.zeros(model.n_input), limits["u_min"], limits["u_max"])
    else:
        previous = np.asarray(previous, dtype=float).reshape(model.n_input).copy()
    extra = []
    for _ in range(30):
        if _pose_close(current, goal, position_tol, heading_tol):
            break
        error = _wrap(float(goal[2] - current[2]))
        if name == "MarineUSVModel":
            raw = np.array([
                float(np.clip(-12.0 * current[3], limits["u_min"][0], limits["u_max"][0])),
                float(np.clip(3.0 * error - 6.0 * current[5], limits["u_min"][1], limits["u_max"][1])),
            ])
        elif name == "UnicycleAccelModel":
            dt_val = max(float(model.dt), 1.0e-3)
            w_des = float(np.clip(2.0 * error, -1.9, 1.9))
            v_des = 0.0 if abs(error) > 0.4 else 0.15
            raw = np.array([
                float(np.clip((v_des - float(current[3])) / dt_val, limits["u_min"][0], limits["u_max"][0])),
                float(np.clip((w_des - float(current[4])) / dt_val, limits["u_min"][1], limits["u_max"][1])),
            ])
        elif name == "AckermannModel":
            steer = float(np.clip(2.2 * error, limits["u_min"][1], limits["u_max"][1]))
            raw = np.array([max(float(limits["u_min"][0]), 0.2), steer])
        else:
            raw = np.array([0.0 if abs(error) > 0.4 else 0.15, float(np.clip(2.0 * error, limits["u_min"][1], limits["u_max"][1]))])
        raw = np.clip(raw, previous + limits["du_min"], previous + limits["du_max"])
        raw = np.clip(raw, limits["u_min"], limits["u_max"])
        applied, nxt = dynamics.step(current, raw, previous)
        moved = math.hypot(float(nxt[0] - goal[0]), float(nxt[1] - goal[1]))
        turned = abs(_wrap(float(goal[2] - nxt[2])))
        if moved > position_tol + 0.08 or turned > abs(error) + 0.02:
            break
        if bool(scene.hits_poses(nxt[:2].reshape(1, 2), np.array([float(nxt[2])]))[0]):
            break
        extra.append(applied)
        previous = applied
        current = nxt
    return extra


def _hybrid(model, dynamics, start, goal, scene: Scene, max_steps: int, deadline: float, fidelity: SearchFidelity | None = None):
    limits = dynamics.limits
    origin_points = np.vstack((
        np.asarray(start[:2], dtype=float),
        np.asarray(goal[:2], dtype=float),
        scene.centers if scene.centers.size else np.zeros((1, 2)),
    ))
    search = fidelity if fidelity is not None else fidelity_preset("fast")
    field, origin, res = _distance_field(scene, goal[:2], origin_points, search.resolution)
    primitives = _primitives(model, limits)
    repeat = _primitive_steps(model, limits)
    radius = _turning_radius(model, limits)
    allow_reverse = _allow_reverse(model, limits)
    position_tol, heading_tol = _tolerances(model)
    start_state = np.asarray(start, dtype=float).copy()
    previous = _initial_input(model, limits)
    start_h = _heuristic(field, origin, res, start_state[:2])
    nodes = [{
        "state": start_state,
        "u": previous,
        "g": 0.0,
        "parent": -1,
        "commands": [],
    }]
    best = {_key(start_state, origin, res, search.heading_bins): 0.0}
    heap = [(start_h, 0.0, 0)]
    expansions = 0
    shot_budget = 0
    while heap and expansions < search.max_expansions:
        if time.perf_counter() > deadline:
            return None, "no collision-free path within search budget"
        _, g_cost, index = heapq.heappop(heap)
        node = nodes[index]
        if g_cost > best.get(_key(node["state"], origin, res, search.heading_bins), math.inf) + 1.0e-6:
            continue
        expansions += 1
        heuristic = _heuristic(field, origin, res, node["state"][:2])
        close_enough = heuristic < 1.2 or math.hypot(node["state"][0] - goal[0], node["state"][1] - goal[1]) < 0.6
        if (not scene.moving) and shot_budget < 2 and close_enough:
            shot_budget += 1
            shot = sample_dubins(node["state"][:3], goal[:3], radius, 0.18)
            if shot is not None and scene.path_clear(shot[:, :2], 0.18):
                stitched = _stitch(nodes, index, shot)
                smoothed_shot = _curvature_smooth(stitched, scene)
                tracked = _track_curve(model, dynamics, start, goal, smoothed_shot, scene, max_steps, 1.0)
                if tracked is None and smoothed_shot is not stitched:
                    tracked = _track_curve(model, dynamics, start, goal, stitched, scene, max_steps, 1.0)
                if tracked is not None:
                    return ("done", tracked), ""
        for primitive in primitives:
            state = node["state"]
            command = node["u"]
            edge = []
            xy = [state[:2].copy()]
            yaw = [float(state[2])]
            alive = True
            for _ in range(repeat):
                command, state = dynamics.step(state, primitive, command)
                xy.append(state[:2].copy())
                yaw.append(float(state[2]))
                edge.append(command)
            pose_xy = np.vstack(xy)
            keep = 0.22 if _plant(model) == "MarineUSVModel" else 0.02
            if scene.moving:
                t0 = float(node.get("t", 0.0))
                times = t0 + np.arange(len(pose_xy)) * float(model.dt)
                if bool(np.any(scene.clearance_timed(pose_xy, np.asarray(yaw), times) < keep)):
                    alive = False
            elif bool(np.any(scene.hits_poses(pose_xy, np.asarray(yaw), margin=keep))):
                alive = False
            if not alive:
                continue
            traveled = float(np.sum(np.linalg.norm(np.diff(np.vstack(xy), axis=0), axis=1)))
            new_g = g_cost + max(traveled, 1.0e-3)
            key = _key(state, origin, res, search.heading_bins)
            if new_g >= best.get(key, math.inf):
                continue
            best[key] = new_g
            nodes.append({
                "state": state,
                "u": command,
                "g": new_g,
                "parent": index,
                "commands": edge,
                "t": float(node.get("t", 0.0)) + repeat * float(model.dt),
            })
            estimate = _heuristic(field, origin, res, state[:2]) + 0.85 * abs(_wrap(float(state[2] - goal[2])))
            heapq.heappush(heap, (new_g + estimate, new_g, len(nodes) - 1))
            goal_dist = math.hypot(float(state[0] - goal[0]), float(state[1] - goal[1]))
            if goal_dist < 1.5 and (goal_dist < 0.7 or expansions % 10 == 0):
                homed = _home_to_goal(model, dynamics, state, goal, scene, command, position_tol, heading_tol)
                if homed is not None:
                    commands = _collect_commands(nodes, len(nodes) - 1)
                    commands.extend(homed)
                    smoothed = _smooth_hybrid_commands(model, dynamics, start, goal, commands, scene, position_tol, heading_tol)
                    if smoothed is not None:
                        return ("done", smoothed), ""
                    replay = _replay_commands(model, dynamics, start, commands)
                    if scene.min_clearance(replay[:, :2], replay[:, 2]) >= 0.0 and _pose_close(replay[-1], goal, position_tol, heading_tol):
                        return ("done", (replay, commands)), ""
            if _pose_close(state, goal, position_tol, heading_tol):
                commands = _collect_commands(nodes, len(nodes) - 1)
                smoothed = _smooth_hybrid_commands(model, dynamics, start, goal, commands, scene, position_tol, heading_tol)
                if smoothed is not None:
                    return ("done", smoothed), ""
                replay = _replay_commands(model, dynamics, start, commands)
                if scene.min_clearance(replay[:, :2], replay[:, 2]) >= -1.0e-6 and _pose_close(replay[-1], goal, position_tol, heading_tol):
                    return ("done", (replay, commands)), ""
    if time.perf_counter() > deadline or expansions >= search.max_expansions:
        return None, "no collision-free path within search budget"
    return None, "no collision-free path"


def _key(state, origin, res, bins: int | None = None) -> tuple[int, int, int]:
    ix, iy = _cell(state[:2], origin, res)
    return ix, iy, _heading_bin(float(state[2]), bins)


def _collect_commands(nodes, index: int) -> list[np.ndarray]:
    commands = []
    while index > 0:
        commands.extend(reversed(nodes[index]["commands"]))
        index = nodes[index]["parent"]
    commands.reverse()
    return commands


def _stitch(nodes, index: int, shot: np.ndarray) -> np.ndarray:
    poses = []
    cursor = index
    while cursor >= 0:
        poses.append(nodes[cursor]["state"][:3])
        cursor = nodes[cursor]["parent"]
    poses.reverse()
    if len(poses) < 2:
        return shot
    prefix = np.zeros((len(poses), 4))
    prefix[:, :3] = np.vstack(poses)
    return np.vstack((prefix, shot[1:]))


def _finish(name: str, states: np.ndarray, commands: np.ndarray, scene: Scene, inflation: float, started: float) -> PlanResult:
    times = np.arange(len(states), dtype=float) * float(states.shape[0] and 0.0)
    # dt is recovered by the caller through t_ref spacing; filled below by plan_se2.
    return PlanResult(
        True,
        "",
        states,
        commands,
        times,
        (time.perf_counter() - started) * 1000.0,
        name,
        scene.min_clearance(states[:, :2], states[:, 2]),
        inflation,
    )


def plan_se2(
    model: DynamicsModel,
    start,
    goal,
    obstacles=None,
    *,
    corridor_half_width: float | None = None,
    max_steps: int = 140,
    deadline_s: float = 1.5,
    fidelity: str | None = None,
) -> PlanResult:
    started = time.perf_counter()
    deadline = started + float(deadline_s)
    footprint = footprint_for(model)
    start = np.asarray(start, dtype=float).reshape(model.n_state)
    goal = np.asarray(goal, dtype=float).reshape(model.n_state)
    scene = Scene(
        obstacles,
        footprint.inflation_m,
        corridor_half_width=corridor_half_width,
        corridor_heading=float(goal[2]) if goal.size > 2 else 0.0,
        corridor_origin=goal[:2],
        offsets_m=footprint.offsets_m,
    )
    scene.build_esdf(np.vstack((start[:2], goal[:2])))
    reason = scene.diagnose(start[:2], goal[:2], float(start[2]), float(goal[2]))
    empty_x = start.reshape(1, -1)
    empty_u = np.zeros((0, model.n_input))
    if reason:
        return PlanResult(False, reason, empty_x, empty_u, np.zeros(1), (time.perf_counter() - started) * 1000.0,
                          "se2_hybrid_astar", scene.min_clearance(start[:2].reshape(1, 2)), footprint.inflation_m)
    position_tol, heading_tol = _tolerances(model)
    dynamics = _Dynamics(model)
    if _pose_close(start, goal, position_tol, heading_tol):
        hold_u = _initial_input(model, dynamics.limits)
        states = [start.copy()]
        commands = []
        current = start.copy()
        for _ in range(4):
            applied, nxt = dynamics.step(current, hold_u, hold_u)
            commands.append(applied)
            states.append(nxt)
            current = nxt
        result = _finish("se2_hybrid_astar", np.vstack(states), np.vstack(commands), scene, footprint.inflation_m, started)
        result.t_ref = np.arange(len(states)) * float(model.dt)
        return result
    # Pure in-place pivot for differential-drive / skid-steer when already within XY tolerance.
    # AckermannModel explicitly excluded (cannot pivot at v=0).
    xy_dist = math.hypot(float(goal[0] - start[0]), float(goal[1] - start[1]))
    if (
        xy_dist < position_tol
        and _plant(model) in ("UnicycleKinematicModel", "IcrSkidSteerModel")
        and int(model.n_input) >= 2
        and float(dynamics.limits["u_min"][0]) <= 0.0 <= float(dynamics.limits["u_max"][0])
    ):
        lim = dynamics.limits
        dt_val = max(float(model.dt), 1.0e-3)
        w_min = float(lim["u_min"][1])
        w_max = float(lim["u_max"][1])
        dw_max = max(abs(float(lim["du_min"][1])), abs(float(lim["du_max"][1])), 0.1)
        current = start.copy()
        prev_u = _initial_input(model, lim)
        states = [current.copy()]
        commands = []
        pivot_ok = True
        for _ in range(int(max_steps)):
            err_yaw = _wrap(float(goal[2]) - float(current[2]))
            if abs(err_yaw) <= min(heading_tol * 0.5, 0.03) and abs(float(prev_u[1])) <= 0.05:
                break
            # Brake cleanly into target yaw using discrete stopping distance w^2 / (2 * a_w).
            a_w = dw_max / dt_val
            w_brake = math.sqrt(max(0.0, 2.0 * a_w * abs(err_yaw)))
            w_des = math.copysign(min(abs(err_yaw) / dt_val, w_brake, w_max if err_yaw >= 0.0 else abs(w_min)), err_yaw)
            raw = np.zeros(int(model.n_input), dtype=float)
            raw[0] = 0.0
            raw[1] = float(np.clip(w_des, w_min, w_max))
            applied, nxt = dynamics.step(current, raw, prev_u)
            if bool(scene.hits_poses(nxt[:2].reshape(1, 2), np.array([float(nxt[2])]))[0]):
                pivot_ok = False
                break
            commands.append(applied)
            states.append(nxt)
            prev_u = applied
            current = nxt
        if pivot_ok and commands and _pose_close(current, goal, position_tol, heading_tol):
            replayed = _replay_commands(model, dynamics, start, commands)
            if scene.min_clearance(replayed[:, :2], replayed[:, 2]) >= -1.0e-6:
                result = _finish("se2_hybrid_astar", replayed, np.vstack(commands), scene, footprint.inflation_m, started)
                result.t_ref = np.arange(len(replayed)) * float(model.dt)
                return result
    limits = dynamics.limits
    radius = _turning_radius(model, limits)
    tracked = None
    if _plant(model) != "MarineUSVModel" and not scene.moving:
        curves = _via_curves(start[:3], goal[:3], scene, radius, _allow_reverse(model, limits))
        curve_deadline = started + 0.55 * float(deadline_s)
        tracked = _try_curves(model, dynamics, start, goal, scene, curves, max_steps, deadline=curve_deadline)
    if tracked is None and time.perf_counter() < deadline:
        found, reason = _hybrid(model, dynamics, start, goal, scene, max_steps, deadline, fidelity_preset(fidelity))
        if found is None:
            return PlanResult(
                False,
                reason or "no collision-free path within search budget",
                empty_x,
                empty_u,
                np.zeros(1),
                (time.perf_counter() - started) * 1000.0,
                "se2_hybrid_astar",
                -1.0,
                footprint.inflation_m,
            )
        kind, payload = found
        if kind == "done":
            tracked = payload
        elif kind == "curve":
            tracked = _track_curve(model, dynamics, start, goal, _curvature_smooth(payload, scene), scene, max_steps, 1.0)
            if tracked is None:
                tracked = _track_curve(model, dynamics, start, goal, payload, scene, max_steps, 0.8)
        else:
            replay = _replay_commands(model, dynamics, start, payload)
            tracked = (replay, np.vstack(payload)) if len(payload) else None
    if tracked is None:
        return PlanResult(
            False,
            "no collision-free path within search budget",
            empty_x,
            empty_u,
            np.zeros(1),
            (time.perf_counter() - started) * 1000.0,
            "se2_hybrid_astar",
            -1.0,
            footprint.inflation_m,
        )
    states, commands = tracked
    # The tracker integrates the fast model. Replay through CasADi so the
    # published arrays are exactly one discrete step apart.
    replayed = _replay_commands(model, dynamics, start, commands)
    times = np.arange(len(replayed)) * float(model.dt)
    if scene.moving:
        timed_clear = float(np.min(scene.clearance_timed(replayed[:, :2], replayed[:, 2], times)))
        blocked = timed_clear < -1.0e-6
    else:
        timed_clear = scene.min_clearance(replayed[:, :2], replayed[:, 2])
        blocked = not scene.path_clear(replayed[:, :2])
    if blocked or not _pose_close(replayed[-1], goal, position_tol + 0.04, heading_tol + 0.05):
        # Numpy and CasADi diverged into a hit or a miss. Keep the numpy trace
        # only when it itself satisfies the contract; otherwise fail closed.
        if scene.moving:
            state_times = np.arange(len(states)) * float(model.dt)
            state_clear = float(np.min(scene.clearance_timed(states[:, :2], states[:, 2], state_times)))
        else:
            state_clear = scene.min_clearance(states[:, :2], states[:, 2])
        if state_clear < -1.0e-6 or not _pose_close(states[-1], goal, position_tol, heading_tol):
            return PlanResult(
                False,
                "no collision-free path within search budget",
                empty_x,
                empty_u,
                np.zeros(1),
                (time.perf_counter() - started) * 1000.0,
                "se2_hybrid_astar",
                -1.0,
                footprint.inflation_m,
            )
        replayed = states
    pos_error = math.hypot(float(replayed[-1, 0] - goal[0]), float(replayed[-1, 1] - goal[1]))
    if pos_error > 0.06 and not scene.moving and len(replayed) < int(max_steps):
        approach = _finish_pivot_approach(
            model,
            dynamics,
            replayed[-1],
            goal,
            scene,
            int(max_steps) - len(replayed),
            None if len(commands) == 0 else np.asarray(commands)[-1],
        )
        if approach:
            stacked = np.vstack((np.asarray(commands, dtype=float), np.vstack(approach)))
            approached = _replay_commands(model, dynamics, start, stacked)
            new_err = math.hypot(float(approached[-1, 0] - goal[0]), float(approached[-1, 1] - goal[1]))
            new_yaw = abs(_wrap(float(approached[-1, 2]) - float(goal[2]))) if approached.shape[1] > 2 else 0.0
            if new_err < pos_error - 0.01 and new_yaw <= 0.06 and scene.min_clearance(approached[:, :2], approached[:, 2]) >= -1.0e-6:
                commands = stacked
                replayed = approached
    heading_error = abs(_wrap(float(replayed[-1, 2]) - float(goal[2]))) if replayed.shape[1] > 2 else 0.0
    align_gate = 0.02 if scene.corridor_half is not None else 0.08
    align_tol = 0.015 if scene.corridor_half is not None else 0.05
    if heading_error > align_gate and not scene.moving and len(replayed) < int(max_steps):
        extra = _align_commands(
            model,
            dynamics,
            replayed[-1],
            goal,
            scene,
            position_tol,
            align_tol,
            None if len(commands) == 0 else np.asarray(commands)[-1],
        )
        if extra:
            stacked = np.vstack((np.asarray(commands, dtype=float), np.vstack(extra)))
            aligned = _replay_commands(model, dynamics, start, stacked)
            if _pose_close(aligned[-1], goal, position_tol + 0.04, heading_tol) and scene.min_clearance(aligned[:, :2], aligned[:, 2]) >= -1.0e-6:
                commands = stacked
                replayed = aligned
    heading_error = abs(_wrap(float(replayed[-1, 2]) - float(goal[2]))) if replayed.shape[1] > 2 else 0.0
    if not scene.moving:
        exact_scene = Scene(
            obstacles,
            footprint.inflation_m,
            corridor_half_width=corridor_half_width,
            corridor_heading=float(replayed[-1, 2]) if (scene.corridor_half is not None and replayed.shape[1] > 2) else (float(goal[2]) if goal.size > 2 else 0.0),
            corridor_origin=replayed[-1, :2] if scene.corridor_half is not None else goal[:2],
            offsets_m=footprint.offsets_m,
        )
        exact_clear = exact_scene.min_clearance(replayed[:, :2], replayed[:, 2] if replayed.shape[1] > 2 else None)
        if exact_clear < -1.0e-6 or (scene.corridor_half is not None and heading_error > 0.35):
            return PlanResult(
                False,
                "no collision-free path within search budget",
                empty_x,
                empty_u,
                np.zeros(1),
                (time.perf_counter() - started) * 1000.0,
                "se2_hybrid_astar",
                -1.0,
                footprint.inflation_m,
            )
    result = _finish("se2_hybrid_astar", replayed, np.vstack(commands), scene, footprint.inflation_m, started)
    result.t_ref = np.arange(len(replayed)) * float(model.dt)
    if scene.moving:
        result.min_clearance_m = float(np.min(scene.clearance_timed(replayed[:, :2], replayed[:, 2], result.t_ref)))
    result.plan_ms = (time.perf_counter() - started) * 1000.0
    result.footprint_circles = footprint_circles(model)
    result.corridors = _corridor_chain(replayed, footprint.inflation_m + 0.2)
    return result


def _corridor_chain(states: np.ndarray, pad: float) -> list[dict]:
    if len(states) == 0:
        return []
    step_limit = max(0.10, 0.45 * float(pad))
    boxes = []
    last = None
    for row in states:
        center = np.asarray(row[:2], dtype=float)
        if last is None or float(np.max(np.abs(center - last))) >= step_limit:
            boxes.append(halfspaces_from_box(center - pad, center + pad))
            last = center
    final = np.asarray(states[-1, :2], dtype=float)
    if last is None or float(np.max(np.abs(final - last))) > 1.0e-6:
        boxes.append(halfspaces_from_box(final - pad, final + pad))
    return boxes
