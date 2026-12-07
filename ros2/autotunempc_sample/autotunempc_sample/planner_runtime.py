"""Goal, obstacle, and corridor helpers shared by the planner node and the offline smoke test."""

from __future__ import annotations

import math

import numpy as np


def make_plant():
    from autotunempc_sample.exported_plant import PLANT
    from autotunempc_sample.mpc_node import build_f_disc

    return PLANT(build_f_disc())


def reference_from_pose(state, pose):
    """Same goal mapping the controller uses for a geometry_msgs Pose."""

    from autotunempc_sample.mpc_node import HOVER_SAFE, NX, _pose_into, x_ref

    state = np.asarray(state, dtype=float).reshape(NX)
    reference = np.array(x_ref, dtype=float).reshape(NX)
    if HOVER_SAFE and NX >= 3:
        reference = np.array(reference, copy=True)
        reference[0] = float(pose.position.x)
        reference[1] = float(pose.position.y)
        reference[2] = float(pose.position.z)
        return reference
    return _pose_into(state, reference, pose)


def obstacles_from_poses(poses, default_radius=0.3):
    """PoseArray convention: position.z is the radius when it is positive."""

    rows = []
    for pose in poses or []:
        position = pose.position
        radius = float(position.z)
        if radius <= 0.0:
            radius = float(default_radius)
        rows.append({"x": float(position.x), "y": float(position.y), "radius": radius})
    return rows


def disks_from_costmap(data, width, height, resolution, origin_x, origin_y, stride=4, limit=8):
    """A few discs covering occupied costmap cells. Empty when nothing is occupied."""

    disks = []
    width = int(width)
    height = int(height)
    step = max(1, int(stride))
    radius = max(float(resolution) * step * 0.5, float(resolution))
    for row in range(0, height, step):
        for col in range(0, width, step):
            value = int(data[row * width + col])
            if value < 100:
                continue
            disks.append(
                {
                    "x": float(origin_x) + (col + 0.5) * float(resolution),
                    "y": float(origin_y) + (row + 0.5) * float(resolution),
                    "radius": radius,
                }
            )
            if len(disks) >= int(limit):
                return disks
    return disks


def apply_planar(x, y, yaw, delta):
    """Apply a planar TF (dx, dy, dyaw) that takes a point into the planning frame."""

    dx, dy, dyaw = (float(item) for item in delta)
    cosine, sine = math.cos(dyaw), math.sin(dyaw)
    return cosine * float(x) - sine * float(y) + dx, sine * float(x) + cosine * float(y) + dy, float(yaw) + dyaw


def try_lookup_planar(buffer, target, source, when, tolerance_s):
    """Planar TF from source into target. None when TF is unavailable or stale."""

    target = str(target or "").strip()
    source = str(source or "").strip()
    if not source or source == target or buffer is None:
        return None
    tol = max(0.0, float(tolerance_s))
    found = None
    try:
        from rclpy.duration import Duration

        found = buffer.lookup_transform(target, source, when, timeout=Duration(seconds=tol))
    except Exception:
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time

            latest = buffer.lookup_transform(target, source, Time(), timeout=Duration(seconds=tol))
            stamp_s = float(getattr(latest.header.stamp, "sec", 0) or 0) + 1.0e-9 * float(
                getattr(latest.header.stamp, "nanosec", 0) or 0
            )
            when_ns = getattr(when, "nanoseconds", None)
            if stamp_s <= 0.0 or when_ns is None:
                found = latest
            else:
                age = abs(float(when_ns) * 1.0e-9 - stamp_s)
                if age <= max(tol, 0.25):
                    found = latest
        except Exception:
            return None
    if found is None:
        return None
    translation = found.transform.translation
    rotation = found.transform.rotation
    qx, qy, qz, qw = float(rotation.x), float(rotation.y), float(rotation.z), float(rotation.w)
    norm_sq = qx * qx + qy * qy + qz * qz + qw * qw
    if not math.isfinite(norm_sq) or norm_sq < 1.0e-6:
        return None
    yaw = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )
    tx, ty = float(translation.x), float(translation.y)
    if not (math.isfinite(tx) and math.isfinite(ty) and math.isfinite(yaw)):
        return None
    return tx, ty, yaw


def apply_obstacle_hook(obstacles, source=None):
    """User hook. A missing hooks module leaves the obstacle list unchanged."""

    try:
        from autotunempc_sample import hooks
    except Exception:
        return obstacles
    try:
        updated = hooks.ingest_custom_obstacles(obstacles, source)
    except Exception:
        return obstacles
    return obstacles if updated is None else updated


def plan_goal(state, goal, obstacles, corridor_half_width=None):
    from autotunempc_sample.mpc_node import CORRIDOR_HALF_WIDTH
    from autotunempc_sample.planner import plan

    width = CORRIDOR_HALF_WIDTH if corridor_half_width is None else corridor_half_width
    return plan(
        make_plant(),
        np.asarray(state, dtype=float),
        np.asarray(goal, dtype=float),
        obstacles,
        corridor_half_width=width,
        max_steps=80,
        deadline_s=1.2,
    )


def pack_corridors(result, samples, obstacles):
    """Fixed-size half-space parameters for the exported NLP. Inactive rows use a huge b."""

    from autotunempc_sample.mpc_node import N_SAFE, SAFE_CORRIDORS, SAFE_DIM, horizon
    from autotunempc_sample.planner.replanner import body_reach, stage_halfspaces

    if not SAFE_CORRIDORS:
        return None
    plant = make_plant()
    polys = stage_halfspaces(
        result.corridors,
        samples,
        obstacles,
        body_reach(plant),
        int(SAFE_DIM),
        dt=float(plant.dt),
    )
    matrix = np.zeros((N_SAFE * SAFE_DIM, horizon + 1))
    bound = np.full((N_SAFE, horizon + 1), 1.0e6)
    for stage, poly in enumerate(polys[: horizon + 1]):
        rows = np.asarray(poly["A"], dtype=float)
        rhs = np.asarray(poly["b"], dtype=float).reshape(-1)
        count = min(N_SAFE, rows.shape[0])
        cols = min(SAFE_DIM, rows.shape[1])
        block = np.zeros((N_SAFE, SAFE_DIM))
        block[:count, :cols] = rows[:count, :cols]
        matrix[:, stage] = np.reshape(block, -1, order="F")
        bound[:count, stage] = rhs[:count]
    return np.concatenate(
        [np.asfortranarray(matrix).reshape(-1, order="F"), np.asfortranarray(bound).reshape(-1, order="F")]
    )


def apply_corridors(controller, flat):
    from autotunempc_sample.mpc_node import N_SAFE, SAFE_CORRIDORS, SAFE_DIM, horizon

    if not SAFE_CORRIDORS or flat is None:
        return
    values = np.asarray(flat, dtype=float)
    a_count = N_SAFE * SAFE_DIM * (horizon + 1)
    controller._safe_A = values[:a_count].reshape((N_SAFE * SAFE_DIM, horizon + 1), order="F")
    controller._safe_b = values[a_count:].reshape((N_SAFE, horizon + 1), order="F")


def step_coupled(state, reference, corridors):
    from autotunempc_sample.mpc_node import FieldController, safe_command, u_prev

    controller = FieldController()
    apply_corridors(controller, corridors)
    command, info = safe_command(controller, state, reference, u_prev)
    return command, info


def safe_stop_command():
    from autotunempc_sample.mpc_node import HOVER_COMMAND, HOVER_SAFE, NU

    if HOVER_SAFE:
        return np.array(HOVER_COMMAND, dtype=float).reshape(NU)
    return np.zeros(NU)


class _Point:
    def __init__(self, x, y, z=0.0):
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)


class _Orientation:
    w, x, y, z = 1.0, 0.0, 0.0, 0.0


class _Pose:
    def __init__(self, x, y, z=0.0):
        self.position = _Point(x, y, z)
        self.orientation = _Orientation()


def plan_between():
    """A /goal_pose beyond one disc, then one corridor-coupled command."""

    from autotunempc_sample.mpc_node import NX, PLANT_ID, x0

    start = np.array(x0, dtype=float).reshape(NX)
    goal_pose = _Pose(float(start[0]) + 2.6, float(start[1]) if NX > 1 else 0.0)
    goal = reference_from_pose(start, goal_pose)
    lateral = 1.5 if PLANT_ID == "marine_usv" else 0.0
    obstacle_pose = _Pose(float(start[0]) + 1.05, (float(start[1]) if NX > 1 else 0.0) + lateral, 0.2)
    obstacles = obstacles_from_poses([obstacle_pose])
    result = plan_goal(start, goal, obstacles)
    if not result.feasible:
        raise AssertionError(result.reason or "no feasible path")
    samples = result.X_ref[: min(len(result.X_ref), 12)]
    flat = pack_corridors(result, samples, obstacles)
    command, _info = step_coupled(start, result.X_ref[min(1, len(result.X_ref) - 1)], flat)
    return command, list(result.footprint_circles or []), list(result.corridors or [])


def blocked_plan_stop():
    """An obstacle covering the goal has no path. The command is the safe stop."""

    from autotunempc_sample.mpc_node import NX, x0

    start = np.array(x0, dtype=float).reshape(NX)
    goal = np.array(start, copy=True)
    goal[0] = float(start[0]) + 3.2
    pose = _Pose(float(goal[0]), float(goal[1]) if NX > 1 else 0.0)
    goal = reference_from_pose(start, pose)
    obstacles = [{"x": float(goal[0]), "y": float(goal[1]) if len(goal) > 1 else 0.0, "radius": 0.9}]
    result = plan_goal(start, goal, obstacles)
    if result.feasible:
        raise AssertionError("a covered goal was treated as reachable")
    return safe_stop_command()
