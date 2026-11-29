"""3D safe-flight corridor and minimum-snap quadrotor planner.

Point-to-point flights use a short A* in the horizontal plane, a tube of
axis-aligned boxes, and a discrete minimum-snap QP. Helix orbit is an explicit
constant-curvature climb outside the inflated cylinder. Both are checked with
the same tilt, thrust, slew, and clearance limits, then replayed through the
discrete model.
"""

from __future__ import annotations

import math
import time

import numpy as np

from autotunempc_sample.planner.dynamics import DynamicsModel
from autotunempc_sample.planner.collision import Scene, footprint_circles, footprint_for, halfspaces_from_box
from autotunempc_sample.planner.result import PlanResult


# Extra standoff on top of the rotor span for localization error and wind.
QUAD_WIND_RESERVE_M = 0.10


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _empty(start, model, inflation, started, reason: str) -> PlanResult:
    state = np.asarray(start, dtype=float).reshape(1, model.n_state)
    return PlanResult(
        False,
        reason,
        state,
        np.zeros((0, model.n_input)),
        np.zeros(1),
        (time.perf_counter() - started) * 1000.0,
        "quad3d_minsnap",
        -1.0,
        inflation,
    )


def _overflight(start, goal, scene: Scene) -> np.ndarray | None:
    """Straight xy when the climb stays above every cylinder it crosses."""

    count = 24
    phase = np.linspace(0.0, 1.0, count)
    xy = np.asarray(start[:2], dtype=float) + np.outer(phase, np.asarray(goal[:2], dtype=float) - np.asarray(start[:2], dtype=float))
    z = float(start[2]) + phase * (float(goal[2]) - float(start[2]))
    xyz = np.column_stack((xy, z))
    if scene.flies_clear(xyz):
        return xy
    return None


def _grid_path(start_xy, goal_xy, scene: Scene, start=None, goal=None) -> np.ndarray | None:
    if start is not None and goal is not None:
        over = _overflight(start, goal, scene)
        if over is not None:
            return over
    if scene.path_clear(np.vstack((start_xy, goal_xy)), 0.05):
        return np.vstack((start_xy, goal_xy))
    res = 0.25
    margin = 1.2
    points = np.vstack((start_xy, goal_xy, scene.centers if scene.centers.size else start_xy))
    lo = np.min(points, axis=0) - margin
    hi = np.max(points, axis=0) + margin
    width = int(max(4, math.ceil((hi[0] - lo[0]) / res)))
    height = int(max(4, math.ceil((hi[1] - lo[1]) / res)))
    xs = lo[0] + (np.arange(width) + 0.5) * res
    ys = lo[1] + (np.arange(height) + 0.5) * res
    grid_x, grid_y = np.meshgrid(xs, ys)
    blocked = scene.hits(np.column_stack((grid_x.ravel(), grid_y.ravel()))).reshape(height, width)

    def cell(xy):
        return (
            int(np.clip(math.floor((xy[0] - lo[0]) / res), 0, width - 1)),
            int(np.clip(math.floor((xy[1] - lo[1]) / res), 0, height - 1)),
        )

    start = cell(start_xy)
    goal = cell(goal_xy)
    if blocked[start[1], start[0]] or blocked[goal[1], goal[0]]:
        return None
    parent = {start: None}
    heap = [(0.0, start)]
    import heapq
    cost = {start: 0.0}
    while heap:
        spent, node = heapq.heappop(heap)
        if node == goal:
            break
        if spent > cost.get(node, math.inf):
            continue
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (node[0] + dx, node[1] + dy)
            if nxt[0] < 0 or nxt[1] < 0 or nxt[0] >= width or nxt[1] >= height or blocked[nxt[1], nxt[0]]:
                continue
            step = res * (math.sqrt(2.0) if dx and dy else 1.0)
            new = spent + step
            if new < cost.get(nxt, math.inf):
                cost[nxt] = new
                parent[nxt] = node
                heapq.heappush(heap, (new, nxt))
    if goal not in parent:
        return None
    cells = []
    cursor = goal
    while cursor is not None:
        cells.append(cursor)
        cursor = parent[cursor]
    cells.reverse()
    path = [np.asarray(start_xy, dtype=float)]
    for ix, iy in cells:
        path.append(np.array([lo[0] + (ix + 0.5) * res, lo[1] + (iy + 0.5) * res]))
    path.append(np.asarray(goal_xy, dtype=float))
    return _shortcut(np.vstack(path), scene)


def _shortcut(path: np.ndarray, scene: Scene) -> np.ndarray:
    if len(path) < 3:
        return path
    kept = [0]
    anchor = 0
    while anchor < len(path) - 1:
        nxt = len(path) - 1
        while nxt > anchor + 1 and not scene.path_clear(np.vstack((path[anchor], path[nxt])), 0.06):
            nxt -= 1
        kept.append(nxt)
        anchor = nxt
    return path[kept]


def _min_snap(samples: np.ndarray, lower: np.ndarray, upper: np.ndarray) -> np.ndarray | None:
    """Discrete minimum-snap QP along one axis. Endpoints stay fixed."""

    count = int(len(samples))
    if count < 6:
        return samples.copy()
    try:
        import osqp
        from scipy import sparse
    except Exception:
        return None
    difference = np.zeros((count - 4, count))
    for index in range(count - 4):
        difference[index, index:index + 5] = (1.0, -4.0, 6.0, -4.0, 1.0)
    hessian = sparse.csc_matrix(difference.T @ difference + 1.0e-4 * np.eye(count))
    bounds_lo = np.asarray(lower, dtype=float).copy()
    bounds_hi = np.asarray(upper, dtype=float).copy()
    bounds_lo[0] = bounds_hi[0] = float(samples[0])
    bounds_lo[-1] = bounds_hi[-1] = float(samples[-1])
    solver = osqp.OSQP()
    solver.setup(
        P=hessian,
        q=np.zeros(count),
        A=sparse.eye(count, format="csc"),
        l=bounds_lo,
        u=bounds_hi,
        verbose=False,
        polishing=True,
    )
    solved = solver.solve()
    if solved.info.status_val not in (1, 2):
        return None
    return np.asarray(solved.x, dtype=float)


def _tubes(points: np.ndarray, scene: Scene, radius: float = 0.18) -> tuple[np.ndarray, np.ndarray]:
    lower = np.zeros_like(points)
    upper = np.zeros_like(points)
    for index, point in enumerate(points):
        for axis in range(3):
            lower[index, axis] = point[axis] - radius
            upper[index, axis] = point[axis] + radius
        if scene.radii.size and axis_clearance_ok(point, scene):
            continue
    # Keep the vertical tube loose; cylinders only constrain xy.
    lower[:, 2] = np.minimum(lower[:, 2], points[:, 2] - 0.4)
    upper[:, 2] = np.maximum(upper[:, 2], points[:, 2] + 0.4)
    return lower, upper


def axis_clearance_ok(point, scene: Scene) -> bool:
    return not bool(scene.hits(np.asarray(point[:2], dtype=float).reshape(1, 2))[0])


def _rest_polynomial(start: float, finish: float, times: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    duration = max(float(times[-1] - times[0]), 1.0e-3)
    phase = np.clip((times - times[0]) / duration, 0.0, 1.0)
    blend = 35 * phase ** 4 - 84 * phase ** 5 + 70 * phase ** 6 - 20 * phase ** 7
    delta = finish - start
    position = start + delta * blend
    # d(blend)/ds * ds/dt
    dblend = (140 * phase ** 3 - 420 * phase ** 4 + 420 * phase ** 5 - 140 * phase ** 6) / duration
    velocity = delta * dblend
    d2 = (420 * phase ** 2 - 1680 * phase ** 3 + 2100 * phase ** 4 - 840 * phase ** 5) / duration ** 2
    accel = delta * d2
    return position, velocity, accel


def _wrap(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _tilt_from_accel(model, state, velocity, command_acc, dt: float) -> np.ndarray:
    """Tilt that produces ``command_acc``, led by the inner-loop lag when it is on."""

    gravity = float(model.gravity)
    drag = float(model.drag)
    pitch_des = math.atan((float(command_acc[0]) + drag * float(state[3])) / gravity)
    roll_des = math.atan(-(float(command_acc[1]) + drag * float(state[4])) / gravity)
    thrust = float(command_acc[2]) + gravity + drag * float(state[5])
    tau = float(getattr(model, "attitude_tau_s", 0.0) or 0.0)
    if tau > 1.0e-6 and int(model.n_input) >= 4 and len(state) >= 9:
        lead = tau / max(float(dt), 1.0e-3)
        roll = float(state[6]) + lead * (roll_des - float(state[6]))
        pitch = float(state[7]) + lead * (pitch_des - float(state[7]))
        speed = math.hypot(float(velocity[0]), float(velocity[1]))
        heading = math.atan2(float(velocity[1]), float(velocity[0])) if speed > 0.15 else float(state[8])
        yaw_rate = _wrap(heading - float(state[8])) / max(float(dt), 1.0e-3)
        return np.array([roll, pitch, thrust, yaw_rate], dtype=float)
    return np.array([roll_des, pitch_des, thrust], dtype=float)


def _commands_from_accel(model, velocity, accel, limits):
    gravity = float(model.gravity)
    drag = float(model.drag)
    pitch = np.arctan((accel[:, 0] + drag * velocity[:, 0]) / gravity)
    roll = np.arctan(-(accel[:, 1] + drag * velocity[:, 1]) / gravity)
    thrust = accel[:, 2] + gravity + drag * velocity[:, 2]
    raw = np.column_stack((roll, pitch, thrust))
    if int(model.n_input) >= 4:
        heading = np.arctan2(velocity[:, 1], velocity[:, 0])
        yaw_rate = np.gradient(heading, max(float(model.dt), 1.0e-3))
        raw = np.column_stack((raw, yaw_rate))
    lo = limits["u_min"]
    hi = limits["u_max"]
    return np.clip(raw, lo, hi)


def _within_limits(commands, limits) -> bool:
    if np.any(commands < limits["u_min"] - 1.0e-6) or np.any(commands > limits["u_max"] + 1.0e-6):
        return False
    delta = np.diff(commands, axis=0)
    return not (
        np.any(delta < limits["du_min"] - 1.0e-6) or np.any(delta > limits["du_max"] + 1.0e-6)
    )


def _limits(model):
    return {
        "u_min": np.asarray(model.bounds.input_min, dtype=float),
        "u_max": np.asarray(model.bounds.input_max, dtype=float),
        "du_min": np.asarray(model.bounds.slew_min, dtype=float),
        "du_max": np.asarray(model.bounds.slew_max, dtype=float),
    }


def _replay(model, start, commands, scene: Scene):
    disturbance = np.zeros(model.n_disturbance)
    state = np.asarray(start, dtype=float).copy()
    rows = [state.copy()]
    applied = []
    previous = np.zeros(model.n_input)
    if model.n_input >= 3:
        previous[2] = float(model.gravity)
    previous = np.clip(previous, model.bounds.input_min, model.bounds.input_max)
    for command in commands:
        lo = np.maximum(model.bounds.input_min, previous + model.bounds.slew_min)
        hi = np.minimum(model.bounds.input_max, previous + model.bounds.slew_max)
        command = np.clip(command, lo, hi)
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        if scene.radii.size and not scene.flies_clear(state[:3].reshape(1, 3)):
            return None
        applied.append(command)
        rows.append(state)
        previous = command
    return np.vstack(rows), np.vstack(applied)


def _track(model, start, pos_ref, vel_ref, acc_ref, scene: Scene, limits):
    disturbance = np.zeros(model.n_disturbance)
    state = np.asarray(start, dtype=float).copy()
    previous = np.zeros(model.n_input)
    if model.n_input >= 3:
        previous[2] = float(model.gravity)
    previous = np.clip(previous, limits["u_min"], limits["u_max"])
    rows = [state.copy()]
    commands = []
    gravity = float(model.gravity)
    drag = float(model.drag)
    for pos, vel, acc in zip(pos_ref, vel_ref, acc_ref):
        error_p = pos - state[:3]
        error_v = vel - state[3:6]
        command_acc = acc + 2.2 * error_p + 1.8 * error_v
        stamp = len(rows) * float(model.dt)
        if scene.radii.size:
            centers = scene.centers + scene.velocity[:, :2] * stamp
            delta = state[:2] - centers
            dist = np.linalg.norm(delta, axis=1)
            gap = dist - scene.radii
            nearest = int(np.argmin(gap))
            below = float(state[2]) < float(scene.heights[nearest]) + scene.velocity[nearest, 2] * stamp + 0.2
            if gap[nearest] < 0.25 and below:
                push = delta[nearest] / max(dist[nearest], 1.0e-6)
                command_acc[:2] = command_acc[:2] + push * (0.25 - float(gap[nearest])) * 12.0
        raw = _tilt_from_accel(model, state, vel, command_acc, float(model.dt))
        lo = np.maximum(limits["u_min"], previous + limits["du_min"])
        hi = np.minimum(limits["u_max"], previous + limits["du_max"])
        command = np.clip(raw, lo, hi)
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        sample = state[:3].reshape(1, 3)
        if scene.radii.size and not (
            scene.flies_clear_timed(sample, np.array([stamp])) if scene.moving else scene.flies_clear(sample)
        ):
            return None
        commands.append(command)
        rows.append(state)
        previous = command
    end = rows[-1]
    if float(np.linalg.norm(end[:3] - pos_ref[-1])) > 0.22 or float(np.linalg.norm(end[3:6])) > 0.45:
        return None
    return np.vstack(rows), np.vstack(commands)


def _sample_path(path_xy: np.ndarray, z0: float, z1: float, count: int) -> np.ndarray:
    gaps = np.linalg.norm(np.diff(path_xy, axis=0), axis=1)
    distance = np.concatenate(([0.0], np.cumsum(gaps)))
    total = max(float(distance[-1]), 1.0e-3)
    grid = np.linspace(0.0, total, count)
    xs = np.interp(grid, distance, path_xy[:, 0])
    ys = np.interp(grid, distance, path_xy[:, 1])
    phase = grid / total
    blend = 35 * phase ** 4 - 84 * phase ** 5 + 70 * phase ** 6 - 20 * phase ** 7
    zs = z0 + (z1 - z0) * blend
    return np.column_stack((xs, ys, zs))


def _fit_references(path: np.ndarray, scene: Scene, duration: float, dt: float):
    count = max(8, int(round(duration / dt)))
    times = np.linspace(0.0, duration, count)
    rough = _sample_path(path, path[0, 2] if path.shape[1] == 3 else 0.0, path[-1, 2] if path.shape[1] == 3 else 0.0, count)
    # path here is xyz if provided; _sample_path expects xy plus we overwrite z below when path is xy.
    return times, rough


def _helix_path(start, goal, scene: Scene) -> np.ndarray:
    center = scene.centers[0] if scene.centers.size else np.zeros(2)
    keep = float(scene.radii.max()) if scene.radii.size else 0.5
    start_radius = float(np.linalg.norm(start[:2] - center))
    goal_radius = float(np.linalg.norm(goal[:2] - center))
    radius = max(keep + 0.1, start_radius, goal_radius)
    theta0 = math.atan2(float(start[1] - center[1]), float(start[0] - center[0]))
    count = 28
    angles = theta0 + np.linspace(0.0, 2.0 * math.pi, count)
    blend = np.linspace(0.0, 1.0, count)
    smooth = blend ** 2 * (3.0 - 2.0 * blend)
    radius_now = radius + (goal_radius - radius) * smooth
    # Stay outside the cylinder even while easing toward the goal radius.
    radius_now = np.maximum(radius_now, keep + 0.08 + QUAD_WIND_RESERVE_M)
    xs = center[0] + radius_now * np.cos(angles)
    ys = center[1] + radius_now * np.sin(angles)
    zs = float(start[2]) + (float(goal[2]) - float(start[2])) * smooth
    path = np.column_stack((xs, ys, zs))
    path[0] = start[:3]
    path[-1] = goal[:3]
    return path


def _references_along(path: np.ndarray, duration: float, dt: float):
    gaps = np.linalg.norm(np.diff(path, axis=0), axis=1)
    distance = np.concatenate(([0.0], np.cumsum(gaps)))
    total = max(float(distance[-1]), 1.0e-3)
    count = max(8, int(math.ceil(duration / dt)))
    times = np.linspace(0.0, duration, count)
    phase = times / max(duration, 1.0e-3)
    # Ease the path parameter so speed and accel vanish at both ends.
    progress = total * (35 * phase ** 4 - 84 * phase ** 5 + 70 * phase ** 6 - 20 * phase ** 7)
    position = np.column_stack([np.interp(progress, distance, path[:, axis]) for axis in range(3)])
    velocity = np.gradient(position, times, axis=0)
    accel = np.gradient(velocity, times, axis=0)
    velocity[0] = 0.0
    velocity[-1] = 0.0
    accel[0] = 0.0
    accel[-1] = 0.0
    return position, velocity, accel


def _duration_for(path: np.ndarray, dt: float, max_steps: int) -> float:
    length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
    # About 0.9 m/s, but never longer than the rollout budget.
    return float(min(max(length / 0.75, 3.0), max_steps * dt * 0.92))


def _yield_to_traffic(path: np.ndarray, scene: Scene, duration: float):
    """Bend or retiming so a constant-velocity obstacle is not on the path."""

    def clear(candidate, span: float) -> bool:
        times = np.linspace(0.0, max(span, 1.0e-3), len(candidate))
        return scene.flies_clear_timed(candidate, times)

    if clear(path, duration):
        return path, duration
    for offset in (1.2, -1.2, 1.8, -1.8, 2.4, -2.4):
        shifted = np.array(path, copy=True)
        bump = np.sin(np.linspace(0.0, math.pi, len(path)))
        shifted[:, 1] = shifted[:, 1] + offset * bump
        shifted[0] = path[0]
        shifted[-1] = path[-1]
        if clear(shifted, duration) and not scene.diagnose(shifted[0, :2], shifted[-1, :2]):
            return shifted, duration
    for scale in (0.62, 1.55):
        if clear(path, duration * scale):
            return path, duration * scale
    return None, duration


def plan_quad(
    model: DynamicsModel,
    start,
    goal,
    obstacles=None,
    *,
    max_steps: int = 140,
    pattern: str | None = None,
    deadline_s: float = 1.5,
) -> PlanResult:
    started = time.perf_counter()
    footprint = footprint_for(model)
    start = np.asarray(start, dtype=float).reshape(model.n_state)
    goal = np.asarray(goal, dtype=float).reshape(model.n_state)
    scene = Scene(obstacles, footprint.inflation_m)
    reason = scene.diagnose(start[:2], goal[:2])
    if reason:
        return _empty(start, model, footprint.inflation_m, started, reason)
    reserved = Scene(obstacles, footprint.inflation_m + QUAD_WIND_RESERVE_M)
    flight = reserved if not reserved.diagnose(start[:2], goal[:2]) else scene
    limits = _limits(model)
    dt = float(model.dt)
    if pattern == "helix":
        path = _helix_path(start, goal, flight)
        name = "quad3d_helix"
    else:
        flat = _grid_path(start[:2], goal[:2], flight, start, goal)
        if flat is None:
            return _empty(start, model, footprint.inflation_m, started, "no collision-free path within search budget")
        path = np.column_stack((flat, np.linspace(float(start[2]), float(goal[2]), len(flat))))
        name = "quad3d_minsnap"
    if scene.moving:
        path, duration = _yield_to_traffic(path, scene, _duration_for(path, dt, max_steps))
        if path is None:
            return _empty(start, model, footprint.inflation_m, started, "no collision-free path within search budget")
    elif not scene.flies_clear(path):
        return _empty(start, model, footprint.inflation_m, started, "no collision-free path within search budget")
    else:
        duration = _duration_for(path, dt, max_steps)
    tracked = None
    for _ in range(6):
        if time.perf_counter() > started + deadline_s:
            break
        position, velocity, accel = _references_along(path, duration, dt)
        # Minimum-snap polish inside a tube around the geometric path.
        lower, upper = _tubes(position, scene, radius=0.12)
        polished = []
        for axis in range(3):
            solved = _min_snap(position[:, axis], lower[:, axis], upper[:, axis])
            polished.append(position[:, axis] if solved is None else solved)
        candidate = np.column_stack(polished)
        times = np.linspace(0.0, duration, len(candidate))
        cand_vel = np.gradient(candidate, times, axis=0)
        cand_acc = np.gradient(cand_vel, times, axis=0)
        if scene.min_clearance(candidate[:, :2]) >= 0.02 and float(np.max(np.abs(cand_acc))) < 8.0:
            position = candidate
            velocity = cand_vel
            accel = cand_acc
        else:
            times = np.linspace(0.0, duration, len(position))
            velocity = np.gradient(position, times, axis=0)
            accel = np.gradient(velocity, times, axis=0)
        hold = 12
        position = np.vstack((position, np.repeat(goal[:3].reshape(1, 3), hold, axis=0)))
        velocity = np.vstack((velocity, np.zeros((hold, 3))))
        accel = np.vstack((accel, np.zeros((hold, 3))))
        if len(position) > max_steps:
            position = position[:max_steps]
            velocity = velocity[:max_steps]
            accel = accel[:max_steps]
        tracked = _track(model, start, position, velocity, accel, scene, limits)
        if tracked is not None:
            break
        duration = min(duration * 1.25, max_steps * dt * 0.95)
    if tracked is None:
        return _empty(start, model, footprint.inflation_m, started, "no collision-free path within search budget")
    states, commands = tracked
    result = PlanResult(
        True,
        "",
        states,
        commands,
        np.arange(len(states)) * dt,
        (time.perf_counter() - started) * 1000.0,
        name,
        float(np.min(scene.clearance_timed(states[:, :2], np.zeros(len(states)), np.arange(len(states)) * dt)))
        if scene.moving
        else scene.min_clearance(states[:, :2]),
        footprint.inflation_m,
        corridors=_bezier_corridors(path, states),
        footprint_circles=footprint_circles(model),
    )
    return result


def _bezier_corridors(path: np.ndarray, states: np.ndarray) -> list[dict]:
    """One convex box per path piece. Control points of a Bézier stay inside it."""

    samples = path if path.shape[1] == 3 else np.column_stack((path, np.zeros(len(path))))
    if len(samples) < 2:
        samples = states[:, :3]
    boxes = []
    stride = max(1, len(samples) // 8)
    piece = samples[::stride]
    if not np.allclose(piece[-1], samples[-1]):
        piece = np.vstack((piece, samples[-1]))
    for begin, finish in zip(piece[:-1], piece[1:]):
        lower = np.minimum(begin, finish) - 0.35
        upper = np.maximum(begin, finish) + 0.35
        # Degree-5 Bézier with the endpoints and two interior points clamped into the box.
        controls = np.linspace(begin, finish, 6)
        controls = np.clip(controls, lower, upper)
        controls[0] = begin
        controls[-1] = finish
        boxes.append(halfspaces_from_box(lower, upper) | {"controls": controls.tolist()})
    return boxes
