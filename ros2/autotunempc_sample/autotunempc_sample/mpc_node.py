"""Standalone MPC controller.

Plant: unicycle_kinematics
Dependencies: casadi, numpy. This file does not import the engine that wrote it.
Q, R, Rd, and Qf are the solved weights. Input bounds and slew bounds are hard.
State bounds use the same slack penalties as a stateless POST /v1/solve
(L1 1000, L2 100) so the first command matches that solve.
"""

from __future__ import annotations

import json
import math
import time

import casadi as ca
import numpy as np
import math

NX = 3
NU = 2
ND = 2
horizon = 12
dt = 0.1
nonlinear = True
timeout_s = 1.0
max_iter = 60
Q = [[14.0, 0.0, 0.0], [0.0, 14.0, 0.0], [0.0, 0.0, 6.0]]
R = [[0.05, 0.0], [0.0, 0.03]]
Rd = [[0.02, 0.0], [0.0, 0.015]]
Qf = [[40.0, 0.0, 0.0], [0.0, 40.0, 0.0], [0.0, 0.0, 14.0]]
N_CROSS = [[0.0, 0.0], [0.0, 0.0], [0.0, 0.0]]
OUTPUT_MATRIX = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
OUTPUT_RATE_W = [0.0, 0.0, 0.0]
PV_LIN_X = [0.0, 0.0, 0.0]
PV_LIN_U = [0.0, 0.0]
PV_LIN_XF = [0.0, 0.0, 0.0]
x_min = [-1000000.0, -1000000.0, -1000000.0]
x_max = [1000000.0, 1000000.0, 1000000.0]
u_min = [0.0, -1.2]
u_max = [1.2, 1.2]
du_min = [-0.7, -0.8]
du_max = [0.7, 0.8]
x0 = [0.0, 0.0, 0.0]
x_ref = [2.0, 0.0, 0.0]
u_prev = [0.0, 0.0]
d_hat = [0.0, 0.0]
slack_l1 = 1000.0
slack_l2 = 100.0
ACTUATOR_DELAY_STEPS = 0
HEADING_INDEX = 2
CORRIDOR_HALF_WIDTH = None
OBSTACLES = []
CORRIDOR_RHO_LIN = 200.0
CORRIDOR_RHO_QUAD = 80.0
OBSTACLE_RHO_LIN = 10000.0
OBSTACLE_RHO_QUAD = 1000.0
ENABLE_DISTURBANCE_OBSERVER = True
OBSERVER_GAIN = 0.25
OBSERVER_CLIP = [0.5, 0.5, 0.35]
OBSERVER_LPF_ALPHA = 0.4665119089088967
D_HAT_MAX = None
D_HAT_LPF_CUTOFF_HZ = 1.0
ENABLE_STAMPED_CMD_VEL = False
ACKERMANN_TWIST_MODE = 'yaw_rate'
CMD_VEL_FRAME_ID = "base_link"
MAX_FALLBACK_STEPS = 2
HOVER_SAFE = False
HOVER_COMMAND = [0.0, 0.0]
QUAD_GRAVITY = 0.0
QUAD_DRAG = 0.0
PLANT_ID = "unicycle_kinematics"
WAYPOINTS = []
DRAG_SURGE = 0.0
DRAG_YAW = 0.0
ROBUST_MARGIN_TIGHTENING = False
OBSERVER_MARGIN_GAIN = 1.0
MARGIN_TIGHTENING_M = 0.0
MARGIN_TIGHTENING_CAP = 0.15
CORRIDOR_MIN_HALF = 0.05
SAFE_CORRIDORS = True
SAFE_DIM = 2
N_SAFE = 8

def build_f_disc():
    x = ca.SX.sym('x', NX)
    u = ca.SX.sym('u', NU)
    d = ca.SX.sym('d', ND)
    def rhs(state, control, disturbance):
        actuated = control + disturbance
        speed = _forward_speed(actuated[0], 0.0001, 0.001)
        yaw_rate = actuated[1]
        heading = state[2]
        return ca.vertcat(speed * ca.cos(heading), speed * ca.sin(heading), yaw_rate)
    step = _rk4(x, u, d, 0.1, rhs)
    return ca.Function('f_disc', [x, u, d], [step])


def _forward_speed(forward, floor, smoothing):
    if smoothing > 0.0:
        gap = forward - floor
        return 0.5 * (forward + floor + ca.sqrt(gap * gap + smoothing * smoothing))
    return ca.fmax(floor, forward)


def _rk4(state, control, disturbance, dt, rhs):
    half = dt / 2.0
    k1 = rhs(state, control, disturbance)
    k2 = rhs(state + half * k1, control, disturbance)
    k3 = rhs(state + half * k2, control, disturbance)
    k4 = rhs(state + dt * k3, control, disturbance)
    return state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def _pack(matrix):
    return np.asfortranarray(np.asarray(matrix, dtype=float)).reshape(-1, order="F")


_LINEAR_EQ_COUNT = 0
LINEAR_A = None
LINEAR_B = None
LINEAR_BD = None

def _equilibrium_linear(reference, disturbance):
    state_matrix, input_matrix, disturbance_matrix = LINEAR_A, LINEAR_B, LINEAR_BD
    reference = np.asarray(reference, dtype=float).reshape(NX)
    disturbance = np.asarray(disturbance, dtype=float).reshape(ND)
    coupling = np.hstack([np.eye(NX) - state_matrix, -input_matrix])
    rhs = disturbance_matrix @ disturbance
    hessian = np.zeros((NX + NU, NX + NU))
    hessian[:NX, :NX] = np.eye(NX)
    hessian[NX:, NX:] = 1.0e-8 * np.eye(NU)
    kkt = np.zeros((NX + NU + NX, NX + NU + NX))
    kkt[: NX + NU, : NX + NU] = hessian
    kkt[: NX + NU, NX + NU :] = coupling.T
    kkt[NX + NU :, : NX + NU] = coupling
    linear = np.zeros(NX + NU + NX)
    linear[:NX] = reference
    linear[NX + NU :] = rhs
    packed = np.linalg.lstsq(kkt, linear, rcond=1e-12)[0]
    state_eq = packed[:NX]
    input_eq = packed[NX : NX + NU]
    inside = (
        np.all(input_eq >= np.asarray(u_min) - 1e-8)
        and np.all(input_eq <= np.asarray(u_max) + 1e-8)
        and np.all(state_eq >= np.asarray(x_min) - 1e-8)
        and np.all(state_eq <= np.asarray(x_max) + 1e-8)
    )
    if inside:
        return state_eq, input_eq, True
    x = ca.SX.sym("x", NX)
    u = ca.SX.sym("u", NU)
    gap = ca.mtimes(np.eye(NX) - state_matrix, x) - ca.mtimes(input_matrix, u) - ca.mtimes(disturbance_matrix, disturbance)
    error = x - reference
    objective = ca.dot(error, error) + 1.0e-8 * ca.dot(u, u)
    global _LINEAR_EQ_COUNT
    _LINEAR_EQ_COUNT += 1
    bounded = ca.nlpsol(
        f"linear_equilibrium_{_LINEAR_EQ_COUNT}",
        "ipopt",
        {"x": ca.vertcat(x, u), "f": objective, "g": gap},
        {"ipopt": {"print_level": 0, "sb": "yes", "max_iter": 80, "tol": 1e-12, "linear_solver": "mumps"}, "print_time": False, "error_on_fail": False},
    )
    raw = bounded(
        x0=np.concatenate([np.clip(state_eq, x_min, x_max), np.clip(input_eq, u_min, u_max)]),
        lbx=np.concatenate([x_min, u_min]),
        ubx=np.concatenate([x_max, u_max]),
        lbg=np.zeros(NX),
        ubg=np.zeros(NX),
    )
    packed = np.asarray(raw["x"], dtype=float).reshape(-1)
    if not np.all(np.isfinite(packed)):
        return reference, np.zeros(NU), False
    state = packed[:NX]
    control = packed[NX:]
    residual = coupling @ packed[: NX + NU] - rhs
    if float(np.max(np.abs(residual))) < 1.0e-6:
        return state, control, True
    return reference, np.zeros(NU), False


def _wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _advance_delay(flow, state, disturbance, queue):
    """Roll the measured state through commands that are already in flight."""

    predicted = np.array(state, dtype=float, copy=True)
    for command in queue:
        predicted = np.asarray(flow(predicted, command, disturbance), dtype=float).reshape(NX)
        if HEADING_INDEX >= 0:
            predicted[HEADING_INDEX] = _wrap_angle(predicted[HEADING_INDEX])
    previous = np.array(queue[-1], dtype=float, copy=True)
    return predicted, previous


def _push_delay(queue, command):
    if not queue:
        return
    queue.pop(0)
    queue.append(np.array(command, dtype=float, copy=True))


def _nominal_step(flow, state, command):
    return np.asarray(flow(state, command, np.zeros(ND)), dtype=float).reshape(NX)


def _stamp_seconds(stamp):
    """ROS time in seconds. A zero stamp means the publisher did not set one."""

    if stamp is None:
        return 0.0
    return float(getattr(stamp, "sec", 0.0) or 0.0) + 1.0e-9 * float(getattr(stamp, "nanosec", 0.0) or 0.0)


def _sensor_data_qos(mode):
    """BEST_EFFORT depth 5, the SensorDataQoS profile KISS-ICP and VIO publish.

    ``reliable`` keeps the older RELIABLE depth-10 profile for a recorder that
    cannot speak best-effort.
    """

    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    label = str(mode or "sensor_data").strip().lower()
    if label == "reliable":
        return QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
    return QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=5,
        durability=DurabilityPolicy.VOLATILE,
    )



def _horizon_preview(step_index, pose, arc_hint):
    """Preview slice for a multi-waypoint path. None keeps the scalar reference."""

    marks = WAYPOINTS
    if len(marks) < 2:
        return None
    if PLANT_ID == "unicycle_kinematics" or PLANT_ID == "icr_skid_steer":
        kind = "planar"
    elif PLANT_ID == "unicycle_accel":
        kind = "planar_accel"
    elif PLANT_ID == "ackermann":
        kind = "ackermann"
    elif PLANT_ID == "marine_usv":
        kind = "marine"
    elif PLANT_ID == "quadrotor_3d":
        kind = "quad"
    else:
        return None
    times = []
    rows = []
    for mark in marks:
        times.append(int(mark[0]))
        state = np.zeros(NX)
        values = list(mark)[1:]
        count = min(NX, len(values))
        for index in range(count):
            state[index] = float(values[index])
        rows.append(state)
    order = list(np.argsort(np.asarray(times, dtype=int)))
    times = [times[index] for index in order]
    refs = np.stack([rows[index] for index in order])
    for earlier, later in zip(times, times[1:]):
        if later <= earlier:
            return None
    pos_dim = 3 if kind == "quad" else 2
    if NX < pos_dim:
        return None
    shifted = refs[:, :pos_dim] - refs[:1, :pos_dim]
    if float(np.max(np.linalg.norm(shifted, axis=1))) < 1.0e-4:
        return None
    _ = int(step_index)
    points = np.asarray(refs[:, :pos_dim], dtype=float)
    seg_len = np.linalg.norm(np.diff(points, axis=0), axis=1)
    cumulative = np.concatenate([np.zeros(1), np.cumsum(seg_len)])
    total = float(cumulative[-1])
    if total < 1.0e-6:
        return None
    flat = np.zeros(pos_dim) if pose is None else np.asarray(pose, dtype=float).reshape(-1)
    position = np.zeros(pos_dim)
    position[: min(pos_dim, flat.shape[0])] = flat[: min(pos_dim, flat.shape[0])]
    best_s = 0.0
    best_dist = 1.0e9
    for index in range(points.shape[0] - 1):
        start_pt = points[index]
        end_pt = points[index + 1]
        delta = end_pt - start_pt
        length_sq = float(np.dot(delta, delta))
        if length_sq < 1.0e-12:
            proj = start_pt
            along = float(cumulative[index])
        else:
            blend = float(np.dot(position - start_pt, delta) / length_sq)
            blend = min(1.0, max(0.0, blend))
            proj = start_pt + blend * delta
            along = float(cumulative[index] + blend * (cumulative[index + 1] - cumulative[index]))
        dist = float(np.linalg.norm(position - proj))
        if dist < best_dist:
            best_dist = dist
            best_s = along
    s0 = best_s
    if float(arc_hint) > s0 + 0.05:
        hint_s = min(float(arc_hint), total)
        hint_index = points.shape[0] - 2
        for cursor in range(points.shape[0] - 1):
            if hint_s <= float(cumulative[cursor + 1]) or cursor == points.shape[0] - 2:
                hint_index = cursor
                break
        hint_span = float(cumulative[hint_index + 1] - cumulative[hint_index])
        hint_alpha = 0.0 if hint_span < 1.0e-9 else (hint_s - float(cumulative[hint_index])) / hint_span
        hinted = (1.0 - hint_alpha) * points[hint_index] + hint_alpha * points[hint_index + 1]
        if float(np.linalg.norm(hinted - position)) <= best_dist + 0.25:
            s0 = hint_s
    u_high = np.asarray(u_max, dtype=float).reshape(-1)
    x_low = np.asarray(x_min, dtype=float).reshape(-1) if "x_min" in globals() else np.zeros(0)
    x_high = np.asarray(x_max, dtype=float).reshape(-1) if "x_max" in globals() else np.zeros(0)
    if kind == "planar_accel":
        cap = float(x_high[3]) if x_high.size >= 4 and float(x_high[3]) < 20.0 else None
    else:
        cap = float(u_high[0]) if (kind == "planar" or kind == "ackermann") and float(u_high[0]) < 20.0 else None

    def _wrap_angle(angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def _segment_heading(index):
        if index >= len(times) - 1 or NX < 3:
            return float(refs[-1, 2]) if NX > 2 else 0.0
        delta = refs[index + 1, :2] - refs[index, :2]
        if float(np.hypot(delta[0], delta[1])) < 1.0e-6:
            return float(refs[min(index + 1, len(times) - 1), 2]) if NX > 2 else 0.0
        return math.atan2(float(delta[1]), float(delta[0]))

    def _segment_index(arc):
        last = points.shape[0] - 2
        for cursor in range(last + 1):
            if arc <= float(cumulative[cursor + 1]) or cursor == last:
                return cursor
        return last

    def _speed_of(index):
        length = float(seg_len[index])
        span_steps = max(int(times[index + 1]) - int(times[index]), 1)
        intended = length / (span_steps * float(dt))
        if kind == "marine" and NX > 3:
            intended = max(intended, abs(float(refs[index, 3])))
        if kind == "quad" and NX > 5:
            magnitude = float(np.linalg.norm(refs[index, 3:6]))
            if magnitude > 0.05:
                intended = max(intended, magnitude)
        if cap is not None:
            intended = min(intended, cap)
        return max(0.0, float(intended))

    pace = 0.0 if s0 >= total - 1.0e-6 else _speed_of(_segment_index(s0))
    if kind == "marine":
        remain = max(0.0, total - s0)
        lateral = best_dist if s0 > 0.2 else 0.0
        cross_scale = 1.0 / (1.0 + 2.0 * lateral * lateral)
        pace = pace * cross_scale
        lead = min(1.15, remain) * max(0.35, cross_scale)
        if remain < 1.0:
            pace = pace * 0.5 * (1.0 - math.cos(math.pi * remain / 1.0))
        if remain < 0.35:
            pace = 0.0
            lead = 0.0
    elif kind == "quad":
        closest = best_s
        scheduled = float(arc_hint) if float(arc_hint) > 0.02 else closest
        remain = max(0.0, total - scheduled)
        if remain > 0.9 and pace < 0.35:
            pace = 0.35
        scheduled = min(total, scheduled + pace * float(dt))
        if closest + 0.45 < scheduled:
            scheduled = closest + 0.45
        lead_cap = 0.32
        if remain < 1.15:
            fade = 0.5 * (1.0 - math.cos(math.pi * min(1.0, remain / 1.15)))
            pace = pace * fade
            lead_cap = min(lead_cap, remain)
        if remain < 0.4:
            pace = 0.0
            scheduled = total
            lead_cap = 0.0
        s0 = float(min(total, scheduled))
        lead = 0.0 if lead_cap <= 0.0 else min(lead_cap, max(0.0, total - s0))
    else:
        lead = 0.0
    sample_origin = min(total, s0 + lead)
    states = np.zeros((horizon + 1, NX))
    velocities = np.zeros((horizon + 1, pos_dim))
    moving = np.zeros(horizon + 1, dtype=bool)

    def _sample_at(arc, advances):
        if arc >= total - 1.0e-4:
            held = refs[-1].copy()
            if kind != "quad" and NX > 2:
                held[2] = _wrap_angle(float(refs[-1, 2]))
            if kind == "marine" and NX > 5:
                held[3] = 0.0
                held[4] = 0.0
                held[5] = 0.0
            if kind == "quad" and NX >= 6:
                held[3] = 0.0
                held[4] = 0.0
                held[5] = 0.0
            return held, np.zeros(pos_dim), False
        index = _segment_index(arc)
        span = float(cumulative[index + 1] - cumulative[index])
        alpha = 0.0 if span < 1.0e-9 else (arc - float(cumulative[index])) / span
        alpha = min(1.0, max(0.0, alpha))
        left = refs[index]
        right = refs[index + 1]
        sampled = (1.0 - alpha) * left + alpha * right
        if NX > 2 and kind != "quad":
            sampled[2] = _wrap_angle(float(left[2]) + alpha * _wrap_angle(float(right[2] - left[2])))
        sampled[:pos_dim] = (1.0 - alpha) * points[index] + alpha * points[index + 1]
        direction = points[index + 1] - points[index]
        norm = float(np.linalg.norm(direction))
        if norm < 1.0e-9:
            direction = np.zeros(pos_dim)
        else:
            direction = direction / norm
        if kind != "quad" and NX > 2 and norm > 1.0e-6:
            heading = math.atan2(float(direction[1]), float(direction[0]))
            if index + 1 < len(times) - 1 and alpha > 0.75:
                nxt = _segment_heading(index + 1)
                beta = (alpha - 0.75) / 0.25
                heading = _wrap_angle(heading + beta * _wrap_angle(nxt - heading))
            remain = total - arc
            if remain < 0.45:
                beta = 1.0 - remain / 0.45
                heading = _wrap_angle(heading + beta * _wrap_angle(float(refs[-1, 2]) - heading))
            sampled[2] = _wrap_angle(heading)
        if not advances:
            if kind == "marine" and NX > 5:
                sampled[3] = 0.0
                sampled[4] = 0.0
                sampled[5] = 0.0
            if kind == "quad" and NX >= 6:
                sampled[3] = 0.0
                sampled[4] = 0.0
                sampled[5] = 0.0
            return sampled, np.zeros(pos_dim), False
        return sampled, direction * pace, True

    for knot in range(horizon + 1):
        arc = min(total, sample_origin + pace * float(dt) * knot)
        advances = bool(arc < total - 1.0e-4 and pace > 1.0e-6)
        sampled, velocity, advances = _sample_at(arc, advances)
        states[knot] = sampled
        velocities[knot] = velocity
        moving[knot] = advances
    yaw_rate = np.zeros(horizon + 1)
    if kind != "quad" and NX > 2:
        for knot in range(horizon):
            if moving[knot]:
                rate = _wrap_angle(float(states[knot + 1, 2] - states[knot, 2])) / float(dt)
                yaw_rate[knot] = min(2.5, max(-2.5, rate))
        if kind == "marine" and NX > 5:
            for knot in range(horizon + 1):
                if not moving[knot]:
                    continue
                speed = float(np.hypot(velocities[knot, 0], velocities[knot, 1]))
                states[knot, 3] = speed
                states[knot, 4] = 0.0
                states[knot, 5] = float(yaw_rate[knot] if knot < horizon else 0.0)
    if kind == "quad" and NX >= 6:
        for knot in range(horizon + 1):
            if moving[knot]:
                states[knot, 3] = velocities[knot, 0]
                states[knot, 4] = velocities[knot, 1]
                states[knot, 5] = velocities[knot, 2]
    low = np.asarray(u_min, dtype=float).reshape(-1)
    high = np.asarray(u_max, dtype=float).reshape(-1)
    if kind == "planar_accel" and NX >= 5:
        v_lo = float(x_low[3]) if x_low.size >= 4 else 0.0
        v_hi = float(x_high[3]) if x_high.size >= 4 else 10.0
        w_lo = float(x_low[4]) if x_low.size >= 5 else -2.5
        w_hi = float(x_high[4]) if x_high.size >= 5 else 2.5
        for knot in range(horizon + 1):
            if moving[knot]:
                speed = float(np.hypot(velocities[knot, 0], velocities[knot, 1]))
                states[knot, 3] = float(min(v_hi, max(v_lo, speed)))
                w_val = float(yaw_rate[knot] if knot < horizon else (yaw_rate[horizon - 1] if horizon > 0 else 0.0))
                states[knot, 4] = float(min(w_hi, max(w_lo, w_val)))
            else:
                states[knot, 3] = 0.0
                states[knot, 4] = 0.0
    inputs = np.zeros((horizon, NU))
    hover = float(QUAD_GRAVITY) if float(QUAD_GRAVITY) > 0.0 else 9.81
    for knot in range(horizon):
        command = np.zeros(NU)
        if kind == "planar_accel" and NX >= 5 and NU >= 2:
            if not moving[knot] and not moving[min(knot + 1, horizon)]:
                command[0] = 0.0
                command[1] = 0.0
            else:
                command[0] = (float(states[knot + 1, 3]) - float(states[knot, 3])) / float(dt)
                command[1] = (float(states[knot + 1, 4]) - float(states[knot, 4])) / float(dt)
        elif not moving[knot]:
            if kind == "quad" and NU > 2:
                command[2] = hover
            if kind == "ackermann" and NX >= 5:
                states[knot, 3] = 0.0
                states[knot, 4] = 0.0
        elif kind == "planar" or kind == "ackermann":
            speed = float(np.hypot(velocities[knot, 0], velocities[knot, 1]))
            command[0] = speed
            if NU > 1:
                if kind == "ackermann":
                    if speed >= 0.05:
                        k_us = max(0.0, float(globals().get("UNDERSTEER_GRADIENT", 0.0) or 0.0))
                        command[1] = math.atan(float(WHEELBASE) * (1.0 + k_us * speed * speed) * float(yaw_rate[knot]) / speed)
                    else:
                        command[1] = 0.0
                else:
                    command[1] = float(yaw_rate[knot])
            if kind == "ackermann" and NX >= 5:
                states[knot, 3] = float(min(high[0], max(low[0], command[0])))
                states[knot, 4] = float(min(high[1], max(low[1], command[1]))) if NU > 1 else 0.0
        elif kind == "marine":
            surge = float(states[knot, 3]) if NX > 3 else 0.0
            rate = float(states[knot, 5]) if NX > 5 else 0.0
            if NU > 0:
                command[0] = float(DRAG_SURGE) * surge * abs(surge)
            if NU > 1:
                command[1] = float(DRAG_YAW) * rate * abs(rate)
        elif kind == "quad" and NU > 2 and hover > 1.0e-6:
            velocity = velocities[knot]
            if moving[min(knot + 1, horizon)]:
                accel = (velocities[min(knot + 1, horizon)] - velocity) / float(dt)
            else:
                accel = -velocity / max(float(dt), 1.0e-6)
            command[0] = math.atan(-(float(accel[1]) + float(QUAD_DRAG) * float(velocity[1])) / hover)
            command[1] = math.atan((float(accel[0]) + float(QUAD_DRAG) * float(velocity[0])) / hover)
            command[2] = float(accel[2]) + hover + float(QUAD_DRAG) * float(velocity[2])
        inputs[knot] = np.minimum(high, np.maximum(low, command))
    if kind == "ackermann" and NX >= 5:
        if horizon > 0 and bool(moving[horizon]) and NU >= 2:
            states[horizon, 3] = float(inputs[horizon - 1, 0])
            states[horizon, 4] = float(inputs[horizon - 1, 1])
        else:
            states[horizon, 3] = 0.0
            states[horizon, 4] = 0.0
    return states, inputs, float(s0)

def _observe(estimate, measured, predicted):
    error = np.asarray(measured, dtype=float).reshape(NX) - np.asarray(predicted, dtype=float).reshape(NX)
    if HEADING_INDEX >= 0:
        error[HEADING_INDEX] = _wrap_angle(error[HEADING_INDEX])
    estimate = np.asarray(estimate, dtype=float).reshape(NX)
    alpha = float(OBSERVER_GAIN)
    updated = (1.0 - alpha) * estimate + alpha * error
    limit = np.asarray(OBSERVER_CLIP, dtype=float).reshape(NX)
    updated = np.clip(updated, -limit, limit)
    blend = float(OBSERVER_LPF_ALPHA)
    filtered = (1.0 - blend) * estimate + blend * updated
    bound = limit
    if D_HAT_MAX is not None:
        bound = np.minimum(limit, float(D_HAT_MAX))
    return np.clip(filtered, -bound, bound)


def _tightening_pad(state_bias):
    """Same clamp as core.spatial.tightening_margin. Zero when tightening is off."""

    if not ROBUST_MARGIN_TIGHTENING:
        return 0.0
    xy = 0.0
    if state_bias is not None:
        bias = np.asarray(state_bias, dtype=float).reshape(-1)
        if bias.size >= 2 and np.isfinite(bias[0]) and np.isfinite(bias[1]):
            xy = math.hypot(float(bias[0]), float(bias[1]))
    raw = float(OBSERVER_MARGIN_GAIN) * xy + max(0.0, float(MARGIN_TIGHTENING_M))
    cap = float(MARGIN_TIGHTENING_CAP)
    if raw < 0.0:
        return 0.0
    if raw > cap:
        return cap
    return float(raw)


def _with_bias(parameter, state_bias):
    if not ENABLE_DISTURBANCE_OBSERVER:
        return parameter
    if state_bias is None:
        state_bias = np.zeros(NX)
    return np.concatenate([parameter, np.asarray(state_bias, dtype=float).reshape(NX)])


class MPCController:
    """One compiled multiple-shooting solve, reused across ticks."""

    def __init__(self):
        self._flow = build_f_disc()
        self._solver, self._lower_x, self._upper_x, self._lower_g, self._upper_g = _build_solver(self._flow)
        if nonlinear:
            self._steady = _build_steady(self._flow)
        else:
            self._steady = None
        self._delay = [np.zeros(NU) for _ in range(int(ACTUATOR_DELAY_STEPS))]
        if SAFE_CORRIDORS:
            self._safe_A = np.zeros((N_SAFE * SAFE_DIM, horizon + 1))
            self._safe_b = np.full((N_SAFE, horizon + 1), 1.0e6)

    def reset_delay(self):
        for command in self._delay:
            command[:] = 0.0

    def step(self, x0, x_ref, u_prev=None, state_bias=None):
        """Return ``(u0, info)`` for this state, reference, and previous input."""

        state0 = np.asarray(x0, dtype=float).reshape(NX)
        reference = np.asarray(x_ref, dtype=float).reshape(NX)
        previous = np.array(globals().get("HOVER_COMMAND", np.zeros(NU)), dtype=float).reshape(NU) if u_prev is None else np.asarray(u_prev, dtype=float).reshape(NU)
        disturbance = np.asarray(d_hat, dtype=float).reshape(ND)
        if self._delay:
            state0, previous = _advance_delay(self._flow, state0, disturbance, self._delay)
        preview_pair = _horizon_preview(int(getattr(self, "_preview_step", 0) or 0), state0, float(getattr(self, "_preview_arc", 0.0) or 0.0))
        if preview_pair is None:
            if nonlinear:
                xs, us, ok = _solve_steady(self._steady, self._flow, reference, disturbance)
            else:
                xs, us, ok = _equilibrium_linear(reference, disturbance)
            if not ok:
                xs = reference
                us = np.zeros(NU)
            state_rows = np.tile(xs, (horizon + 1, 1))
            input_rows = np.tile(us, (horizon, 1))
        else:
            state_rows = np.asarray(preview_pair[0], dtype=float)
            input_rows = np.asarray(preview_pair[1], dtype=float)
            self._preview_arc = float(preview_pair[2])
            xs = np.asarray(state_rows[-1], dtype=float)
            us = np.asarray(input_rows[0], dtype=float)
        forecast = np.tile(disturbance, (horizon, 1))
        parameter = np.concatenate(
            [
                state0,
                _pack(state_rows.T),
                _pack(input_rows.T),
                _pack(forecast.T),
                previous,
                _pack(Q),
                _pack(R),
                _pack(Rd),
                _pack(Qf),
                np.array([slack_l1, slack_l2], dtype=float),
            ]
        )
        parameter = _with_bias(parameter, state_bias)
        if ROBUST_MARGIN_TIGHTENING:
            parameter = np.concatenate([parameter, np.array([_tightening_pad(state_bias)], dtype=float)])
        if SAFE_CORRIDORS:
            parameter = np.concatenate(
                [
                    parameter,
                    np.asfortranarray(self._safe_A).reshape(-1, order="F"),
                    np.asfortranarray(self._safe_b).reshape(-1, order="F"),
                ]
            )
        guess = _feasible_guess(self._flow, state0, input_rows, forecast, previous)
        guess = _seed_obstacle_bypass(guess, state0, xs, previous)
        started = time.perf_counter()
        solved = self._solver(
            x0=guess,
            lbx=self._lower_x,
            ubx=self._upper_x,
            lbg=self._lower_g,
            ubg=self._upper_g,
            p=parameter,
        )
        elapsed = time.perf_counter() - started
        stats = self._solver.stats()
        decision = np.asarray(solved["x"], dtype=float).reshape(-1)
        input_flat = decision[NX * (horizon + 1) : NX * (horizon + 1) + NU * horizon]
        u0 = input_flat[:NU].copy()
        control_horizon = None
        if input_flat.size == NU * horizon and np.all(np.isfinite(input_flat)):
            control_horizon = np.array(input_flat, dtype=float).reshape((NU, horizon), order="F").T
        info = {
            "status": stats.get("return_status"),
            "success": bool(stats.get("success")),
            "solve_time_s": elapsed,
            "iter_count": stats.get("iter_count"),
            "control_horizon": control_horizon,
        }
        if self._delay:
            _push_delay(self._delay, u0)
        return u0, info


def _build_steady(flow):
    state = ca.SX.sym("x", NX)
    control = ca.SX.sym("u", NU)
    reference = ca.SX.sym("ref", NX)
    disturbance = ca.SX.sym("d", ND)
    residual = flow(state, control, disturbance) - state
    error = state - reference
    objective = ca.dot(error, error) + 1.0e-8 * ca.dot(control, control)
    solver = ca.nlpsol(
        "steady_state",
        "ipopt",
        {"x": ca.vertcat(state, control), "f": objective, "g": residual, "p": ca.vertcat(reference, disturbance)},
        {
            "ipopt": {
                "print_level": 0,
                "sb": "yes",
                "max_iter": 60,
                "tol": 1.0e-12,
                "acceptable_tol": 1.0e-10,
                "constr_viol_tol": 1.0e-10,
                "bound_relax_factor": 0.0,
                "linear_solver": "mumps",
            },
            "print_time": False,
            "error_on_fail": False,
            "expand": True,
        },
    )
    residual_fn = ca.Function("steady_residual", [state, control, disturbance], [residual])
    return solver, residual_fn


def _solve_steady(bundle, flow, reference, disturbance):
    solver, residual_fn = bundle
    reference = np.asarray(reference, dtype=float).reshape(NX)
    disturbance = np.asarray(disturbance, dtype=float).reshape(ND)
    # Same early-out as core.steady_state: a reference that is already an
    # equilibrium at zero input must come back unchanged. The midpoint-thrust
    # seed otherwise walks heading on a singular rest map.
    zero = np.zeros(NU)
    held = np.asarray(residual_fn(reference, zero, disturbance), dtype=float).reshape(-1)
    if held.size and np.all(np.isfinite(held)) and float(np.max(np.abs(held))) <= 1.0e-6:
        return np.array(reference, copy=True), zero, True
    seed = np.concatenate(
        [
            np.clip(reference, x_min, x_max),
            np.clip(0.5 * (np.asarray(u_min) + np.asarray(u_max)), u_min, u_max),
        ]
    )
    raw = solver(
        x0=seed,
        lbx=np.concatenate([x_min, u_min]),
        ubx=np.concatenate([x_max, u_max]),
        lbg=np.zeros(NX),
        ubg=np.zeros(NX),
        p=np.concatenate([reference, disturbance]),
    )
    packed = np.asarray(raw["x"], dtype=float).reshape(-1)
    if not np.all(np.isfinite(packed)):
        return reference, np.zeros(NU), False
    state = packed[:NX]
    control = packed[NX:]
    gap = np.asarray(residual_fn(state, control, disturbance), dtype=float).reshape(-1)
    if float(np.max(np.abs(gap))) <= 1.0e-6:
        return state, control, True
    return reference, np.zeros(NU), False


def _spatial_slack_count():
    count = 0
    if CORRIDOR_HALF_WIDTH is not None and NX >= 3:
        count += horizon
    if OBSTACLES and NX >= 2:
        count += len(OBSTACLES) * (horizon + 1)
    if SAFE_CORRIDORS:
        count += N_SAFE * (horizon + 1)
    return count


def _seed_obstacle_bypass(guess, state0, goal, previous):
    """Lateral cosine bump so a dead-center keep-out is not a straight-line seed."""

    if (not OBSTACLES) or NX < 2:
        return guess
    circles = []
    for circle in OBSTACLES:
        margin = 0.0
        if len(circle) > 3:
            margin = float(circle[3])
        radius = float(circle[2]) + margin
        if radius > 0.0:
            circles.append((float(circle[0]), float(circle[1]), radius))
    if not circles:
        return guess
    n_state = NX * (horizon + 1)
    states = np.array(guess[:n_state], dtype=float, copy=True).reshape((NX, horizon + 1), order="F").T
    goal_xy = np.asarray(goal, dtype=float).reshape(-1)
    start = np.array([float(states[0, 0]), float(states[0, 1])], dtype=float)
    end = np.array([float(goal_xy[0]), float(goal_xy[1])], dtype=float)
    count = int(states.shape[0])
    straight = np.zeros((count, 2), dtype=float)
    for index in range(count):
        blend = 0.0 if count == 1 else index / (count - 1)
        straight[index, 0] = (1.0 - blend) * start[0] + blend * end[0]
        straight[index, 1] = (1.0 - blend) * start[1] + blend * end[1]
    guess_xy = states[:, :2].copy()
    delta = guess_xy[-1] - guess_xy[0]
    travel = float(np.hypot(delta[0], delta[1]))
    heading = float(states[0, 2]) if NX >= 3 else 0.0
    if travel >= 1e-6:
        heading = float(math.atan2(delta[1], delta[0]))
    stalled = travel < 0.15
    if not stalled:
        tangent_guess = delta / travel
        for cx, cy, radius in circles:
            along = float((cx - guess_xy[0, 0]) * tangent_guess[0] + (cy - guess_xy[0, 1]) * tangent_guess[1])
            if along > radius and travel < along - 0.5 * radius:
                stalled = True
                break

    def _on_chord(xy, aim):
        direction = np.array([math.cos(aim), math.sin(aim)])
        normal = np.array([-direction[1], direction[0]])
        offset = xy - start
        lateral = np.abs(offset[:, 0] * normal[0] + offset[:, 1] * normal[1])
        if lateral.size == 0:
            return True
        return float(np.max(lateral)) <= 0.02

    def _segment_gap(left, right, cx, cy):
        delta = right - left
        length_sq = float(delta[0] * delta[0] + delta[1] * delta[1])
        if length_sq < 1.0e-12:
            return float(np.hypot(cx - left[0], cy - left[1]))
        blend = float(((cx - left[0]) * delta[0] + (cy - left[1]) * delta[1]) / length_sq)
        blend = min(1.0, max(0.0, blend))
        nearest = left + blend * delta
        return float(np.hypot(cx - nearest[0], cy - nearest[1]))

    def _polyline_hits(xy, cx, cy, radius):
        if np.any(np.hypot(xy[:, 0] - cx, xy[:, 1] - cy) < radius - 1.0e-9):
            return True
        for index in range(int(xy.shape[0]) - 1):
            if _segment_gap(xy[index], xy[index + 1], cx, cy) <= radius - 1.0e-9:
                return True
        return False

    def _ray_hits(aim, cx, cy, radius):
        direction = np.array([math.cos(aim), math.sin(aim)])
        reach = float(np.hypot(end[0] - start[0], end[1] - start[1]))
        along = float((cx - start[0]) * direction[0] + (cy - start[1]) * direction[1])
        if along <= 1.0e-6 or along > reach + radius:
            return False
        nearest = start + along * direction
        return float(np.hypot(cx - nearest[0], cy - nearest[1])) <= radius + 1.0e-9

    def _meets(xy, aim):
        for cx, cy, radius in circles:
            if _polyline_hits(xy, cx, cy, radius):
                return True
        if not _on_chord(xy, aim):
            return False
        for cx, cy, radius in circles:
            if _ray_hits(aim, cx, cy, radius):
                return True
        return False

    aim = heading
    base = straight if stalled and _meets(straight, aim) else guess_xy
    base_delta = base[-1] - base[0]
    base_travel = float(np.hypot(base_delta[0], base_delta[1]))
    if base_travel >= 1e-6:
        aim = float(math.atan2(base_delta[1], base_delta[0]))
    if not _meets(base, aim):
        return guess
    chord = end - start
    chord_length = float(np.hypot(chord[0], chord[1]))
    if chord_length < 1e-6:
        tangent = np.array([1.0, 0.0])
    else:
        tangent = chord / chord_length
    normal = np.array([-tangent[1], tangent[0]])
    limit = None
    if CORRIDOR_HALF_WIDTH is not None:
        room = float(CORRIDOR_HALF_WIDTH) - 0.05
        if room > 0.0:
            limit = room
    along_centers = []
    for cx, cy, radius in circles:
        along_centers.append((cx - start[0]) * tangent[0] + (cy - start[1]) * tangent[1])
    lateral = [0.0] * count
    for circle_index, circle in enumerate(circles):
        cx, cy, radius = circle
        hit = _polyline_hits(base, cx, cy, radius)
        if (not hit) and _on_chord(base, aim):
            hit = _ray_hits(aim, cx, cy, radius)
        if not hit:
            continue
        nearest = 0
        nearest_gap = 1.0e9
        for index in range(count):
            along = abs((base[index, 0] - cx) * tangent[0] + (base[index, 1] - cy) * tangent[1])
            if along < nearest_gap:
                nearest_gap = along
                nearest = index
        local = (base[nearest, 0] - cx) * normal[0] + (base[nearest, 1] - cy) * normal[1]
        cross = (cx - start[0]) * normal[0] + (cy - start[1]) * normal[1]
        if limit is None:
            if abs(local) > 0.02:
                side = 1.0 if local > 0.0 else -1.0
            elif abs(cross) <= 1.0e-6:
                side = 1.0
            else:
                side = -1.0 if cross > 0.0 else 1.0
        else:
            plus_room = limit - (cross + radius)
            minus_room = limit + (cross - radius)
            if abs(local) > radius + 0.02:
                side = 1.0 if local > 0.0 else -1.0
            elif plus_room > minus_room + 1.0e-6:
                side = 1.0
            elif minus_room > plus_room + 1.0e-6:
                side = -1.0
            else:
                side = 1.0
        gap_to_neighbor = 4.0
        for other_index, other_along in enumerate(along_centers):
            if other_index == circle_index:
                continue
            gap_to_neighbor = min(gap_to_neighbor, abs(along_centers[circle_index] - other_along))
        sigma = min(max(0.95, 1.6 * radius), max(0.7, 0.48 * gap_to_neighbor))
        amplitude = radius + 0.08
        if limit is not None and amplitude > limit:
            amplitude = limit
        if amplitude <= 1.0e-6:
            continue
        for index in range(1, count):
            along = (straight[index, 0] - cx) * tangent[0] + (straight[index, 1] - cy) * tangent[1]
            if abs(along) >= sigma:
                continue
            window = 0.5 * (1.0 + math.cos(math.pi * along / sigma))
            lateral[index] = lateral[index] + side * amplitude * window
    xy = np.array(base, copy=True)
    for index in range(1, count):
        xy[index, 0] = xy[index, 0] + lateral[index] * normal[0]
        xy[index, 1] = xy[index, 1] + lateral[index] * normal[1]
    if limit is not None and chord_length >= 1e-6:
        for index in range(1, count):
            offset = xy[index] - straight[index]
            lateral = float(offset[0] * normal[0] + offset[1] * normal[1])
            if lateral > limit:
                lateral = limit
            if lateral < -limit:
                lateral = -limit
            xy[index] = straight[index] + lateral * normal
    if np.allclose(xy, guess_xy, rtol=0.0, atol=1e-12):
        return guess
    states[1:, 0] = xy[1:, 0]
    states[1:, 1] = xy[1:, 1]
    sample = float(dt) if float(dt) > 0.0 else 0.1
    if HEADING_INDEX >= 0:
        for index in range(1, count):
            if index + 1 < count:
                step_x = float(states[index + 1, 0] - states[index - 1, 0])
                step_y = float(states[index + 1, 1] - states[index - 1, 1])
            else:
                step_x = float(states[index, 0] - states[index - 1, 0])
                step_y = float(states[index, 1] - states[index - 1, 1])
            if math.hypot(step_x, step_y) > 1e-6:
                states[index, HEADING_INDEX] = math.atan2(step_y, step_x)
    if NX >= 6 and HEADING_INDEX < 0:
        for index in range(1, count):
            states[index, 3] = (states[index, 0] - states[index - 1, 0]) / sample
            states[index, 4] = (states[index, 1] - states[index - 1, 1]) / sample
    if NX >= 6 and HEADING_INDEX == 2:
        for index in range(1, count):
            delta_x = float(states[index, 0] - states[index - 1, 0])
            delta_y = float(states[index, 1] - states[index - 1, 1])
            psi = float(states[index, 2])
            states[index, 3] = (delta_x * math.cos(psi) + delta_y * math.sin(psi)) / sample
            states[index, 4] = 0.0
            turn = math.atan2(
                math.sin(float(states[index, 2] - states[index - 1, 2])),
                math.cos(float(states[index, 2] - states[index - 1, 2])),
            )
            states[index, 5] = turn / sample
    packed = np.array(guess, dtype=float, copy=True)
    packed[:n_state] = np.asfortranarray(states.T).reshape(-1, order="F")
    slack = np.maximum(states - np.asarray(x_max, dtype=float).reshape(1, -1), 0.0)
    slack = np.maximum(slack, np.asarray(x_min, dtype=float).reshape(1, -1) - states)
    input_count = NU * horizon
    slack_at = n_state + input_count
    packed[slack_at:slack_at + n_state] = np.asfortranarray(slack.T).reshape(-1, order="F")
    prior = np.zeros(NU) if previous is None else np.asarray(previous, dtype=float).reshape(NU).copy()
    commands = None
    if NX == 3:
        wheelbase = 0.0
        try:
            wheelbase = float(WHEELBASE)
        except NameError:
            wheelbase = 0.0
        commands = np.zeros((horizon, NU), dtype=float)
        for stage in range(horizon):
            step_x = float(states[stage + 1, 0] - states[stage, 0])
            step_y = float(states[stage + 1, 1] - states[stage, 1])
            speed = math.hypot(step_x, step_y) / sample
            turn = math.atan2(
                math.sin(float(states[stage + 1, 2] - states[stage, 2])),
                math.cos(float(states[stage + 1, 2] - states[stage, 2])),
            )
            yaw_rate = turn / sample
            command = np.zeros(NU, dtype=float)
            command[0] = speed
            if NU > 1:
                if wheelbase > 0.0 and abs(speed) > 1e-3:
                    k_us = float(globals().get("UNDERSTEER_GRADIENT", 0.0) or 0.0)
                    command[1] = math.atan2(wheelbase * (1.0 + k_us * speed * speed) * yaw_rate, speed)
                else:
                    command[1] = yaw_rate
            command = np.clip(command, u_min, u_max)
            command = np.clip(command, prior + np.asarray(du_min), prior + np.asarray(du_max))
            command = np.clip(command, u_min, u_max)
            commands[stage] = command
            prior = command
    elif QUAD_GRAVITY > 0.0 and NU >= 3:
        commands = np.zeros((horizon, NU), dtype=float)
        gravity = float(QUAD_GRAVITY)
        for stage in range(horizon):
            accel_x = float(states[stage + 1, 3] - states[stage, 3]) / sample
            accel_y = float(states[stage + 1, 4] - states[stage, 4]) / sample
            command = np.zeros(NU, dtype=float)
            command[0] = math.atan2(-accel_y, gravity)
            command[1] = math.atan2(accel_x, gravity)
            command[2] = gravity
            command = np.clip(command, u_min, u_max)
            command = np.clip(command, prior + np.asarray(du_min), prior + np.asarray(du_max))
            command = np.clip(command, u_min, u_max)
            commands[stage] = command
            prior = command
    elif NX >= 6 and NU == 2 and HEADING_INDEX == 2:
        commands = np.zeros((horizon, NU), dtype=float)
        for stage in range(horizon):
            step_x = float(states[stage + 1, 0] - states[stage, 0])
            step_y = float(states[stage + 1, 1] - states[stage, 1])
            speed = math.hypot(step_x, step_y) / sample
            turn = math.atan2(
                math.sin(float(states[stage + 1, 2] - states[stage, 2])),
                math.cos(float(states[stage + 1, 2] - states[stage, 2])),
            )
            command = np.zeros(NU, dtype=float)
            command[0] = speed * 8.0
            command[1] = (turn / sample) * 4.0
            command = np.clip(command, u_min, u_max)
            command = np.clip(command, prior + np.asarray(du_min), prior + np.asarray(du_max))
            command = np.clip(command, u_min, u_max)
            commands[stage] = command
            prior = command
    if commands is not None:
        packed[n_state:n_state + input_count] = np.asfortranarray(commands.T).reshape(-1, order="F")
    return packed


def _feasible_guess(flow, state0, input_reference, disturbance_forecast, input_prev):
    state_guess = np.zeros((NX, horizon + 1))
    input_guess = np.zeros((NU, horizon))
    state_guess[:, 0] = state0
    command = np.array(input_prev, dtype=float, copy=True)
    for stage in range(horizon):
        target = np.clip(input_reference[stage], u_min, u_max)
        delta = np.clip(target - command, du_min, du_max)
        command = np.clip(command + delta, u_min, u_max)
        previous = input_prev if stage == 0 else input_guess[:, stage - 1]
        command = np.clip(command, previous + np.asarray(du_min), previous + np.asarray(du_max))
        command = np.clip(command, u_min, u_max)
        input_guess[:, stage] = command
        state_guess[:, stage + 1] = np.asarray(
            flow(state_guess[:, stage], command, disturbance_forecast[stage]), dtype=float
        ).reshape(NX)
    slack_guess = np.maximum(state_guess - np.asarray(x_max).reshape(-1, 1), 0.0)
    slack_guess = np.maximum(slack_guess, np.asarray(x_min).reshape(-1, 1) - state_guess)
    packed = [_pack(state_guess), _pack(input_guess), _pack(slack_guess)]
    extra = _spatial_slack_count()
    if extra:
        packed.append(np.zeros(extra))
    return np.concatenate(packed)


def _build_solver(flow):
    n_state = NX
    n_input = NU
    n_disturbance = ND
    state_nodes = ca.SX.sym("state_nodes", n_state, horizon + 1)
    input_nodes = ca.SX.sym("input_nodes", n_input, horizon)
    slack_nodes = ca.SX.sym("slack_nodes", n_state, horizon + 1)
    state0 = ca.SX.sym("state0", n_state)
    state_ref = ca.SX.sym("state_ref", n_state, horizon + 1)
    input_ref = ca.SX.sym("input_ref", n_input, horizon)
    disturbance_ref = ca.SX.sym("disturbance_ref", n_disturbance, horizon)
    input_prev = ca.SX.sym("input_prev", n_input)
    stage_weight = ca.SX.sym("stage_weight", n_state, n_state)
    input_weight = ca.SX.sym("input_weight", n_input, n_input)
    slew_weight = ca.SX.sym("slew_weight", n_input, n_input)
    terminal_weight = ca.SX.sym("terminal_weight", n_state, n_state)
    penalty_l1 = ca.SX.sym("slack_l1")
    penalty_l2 = ca.SX.sym("slack_l2")
    cost = 0
    defects = []
    equality = []
    lower = []
    upper = []
    defects.append(state_nodes[:, 0] - state0)
    equality.extend([True] * n_state)
    lower.extend([0.0] * n_state)
    upper.extend([0.0] * n_state)
    state_bias = ca.SX.sym("state_bias", n_state) if ENABLE_DISTURBANCE_OBSERVER else None
    has_cross = bool(np.any(np.asarray(N_CROSS, dtype=float) != 0.0))
    has_pv_lin_x = bool(np.any(np.asarray(PV_LIN_X, dtype=float) != 0.0))
    has_pv_lin_u = bool(np.any(np.asarray(PV_LIN_U, dtype=float) != 0.0))
    has_pv_lin_xf = bool(np.any(np.asarray(PV_LIN_XF, dtype=float) != 0.0))
    has_output_rate = bool(np.any(np.asarray(OUTPUT_RATE_W, dtype=float) > 0.0))
    n_cross_dm = ca.DM(N_CROSS)
    pv_lin_x_dm = ca.DM(PV_LIN_X)
    pv_lin_u_dm = ca.DM(PV_LIN_U)
    pv_lin_xf_dm = ca.DM(PV_LIN_XF)
    output_mat_dm = ca.DM(OUTPUT_MATRIX)
    output_rate_dm = ca.DM(OUTPUT_RATE_W)
    for stage in range(horizon):
        state_error = state_nodes[:, stage] - state_ref[:, stage]
        if HEADING_INDEX >= 0:
            state_error = ca.vertcat(*[
                ca.atan2(ca.sin(state_error[index]), ca.cos(state_error[index])) if index == HEADING_INDEX else state_error[index]
                for index in range(n_state)
            ])
        input_error = input_nodes[:, stage] - input_ref[:, stage]
        cost = cost + ca.dot(state_error, ca.mtimes(stage_weight, state_error))
        cost = cost + ca.dot(input_error, ca.mtimes(input_weight, input_error))
        if has_cross:
            cost = cost + 2.0 * ca.dot(state_error, ca.mtimes(n_cross_dm, input_error))
        if has_pv_lin_x:
            cost = cost + ca.dot(pv_lin_x_dm, state_error)
        if has_pv_lin_u:
            cost = cost + ca.dot(pv_lin_u_dm, input_error)
        if stage == 0:
            slew = input_nodes[:, stage] - input_prev
        else:
            slew = input_nodes[:, stage] - input_nodes[:, stage - 1]
        cost = cost + ca.dot(slew, ca.mtimes(slew_weight, slew))
        predicted = flow(state_nodes[:, stage], input_nodes[:, stage], disturbance_ref[:, stage])
        if ENABLE_DISTURBANCE_OBSERVER:
            predicted = predicted + state_bias
        if has_output_rate:
            y_rate = ca.mtimes(output_mat_dm, predicted - state_nodes[:, stage]) / float(dt)
            cost = cost + ca.dot(y_rate, output_rate_dm * y_rate)
        defects.append(state_nodes[:, stage + 1] - predicted)
        equality.extend([True] * n_state)
        lower.extend([0.0] * n_state)
        upper.extend([0.0] * n_state)
        defects.append(slew)
        equality.extend([False] * n_input)
        lower.extend(list(du_min))
        upper.extend(list(du_max))
    terminal_error = state_nodes[:, horizon] - state_ref[:, horizon]
    if HEADING_INDEX >= 0:
        terminal_error = ca.vertcat(*[
            ca.atan2(ca.sin(terminal_error[index]), ca.cos(terminal_error[index])) if index == HEADING_INDEX else terminal_error[index]
            for index in range(n_state)
        ])
    cost = cost + ca.dot(terminal_error, ca.mtimes(terminal_weight, terminal_error))
    if has_pv_lin_xf:
        cost = cost + ca.dot(pv_lin_xf_dm, terminal_error)
    cost = cost + penalty_l1 * ca.sum1(ca.vec(slack_nodes))
    cost = cost + penalty_l2 * ca.sumsqr(slack_nodes)
    for stage in range(horizon + 1):
        defects.append(state_nodes[:, stage] - slack_nodes[:, stage] - ca.DM(x_max))
        equality.extend([False] * n_state)
        lower.extend([float("-inf")] * n_state)
        upper.extend([0.0] * n_state)
        defects.append(ca.DM(x_min) - state_nodes[:, stage] - slack_nodes[:, stage])
        equality.extend([False] * n_state)
        lower.extend([float("-inf")] * n_state)
        upper.extend([0.0] * n_state)
    extra_decision = []
    tighten = None
    if ROBUST_MARGIN_TIGHTENING:
        tighten = ca.SX.sym("tighten")
    corridor_limit = None
    if CORRIDOR_HALF_WIDTH is not None:
        corridor_limit = float(CORRIDOR_HALF_WIDTH)
        if tighten is not None:
            corridor_limit = ca.fmax(float(CORRIDOR_MIN_HALF), float(CORRIDOR_HALF_WIDTH) - tighten)
    if CORRIDOR_HALF_WIDTH is not None and NX >= 3:
        corr = ca.SX.sym("s_corr", horizon)
        extra_decision.append(corr)
        for stage in range(1, horizon + 1):
            dx = state_nodes[0, stage] - state_ref[0, stage]
            dy = state_nodes[1, stage] - state_ref[1, stage]
            psi = state_ref[2, stage]
            lateral = -ca.sin(psi) * dx + ca.cos(psi) * dy
            slack = corr[stage - 1]
            defects.append(lateral - slack - corridor_limit)
            defects.append(-lateral - slack - corridor_limit)
            equality.extend([False, False])
            lower.extend([float("-inf"), float("-inf")])
            upper.extend([0.0, 0.0])
            cost = cost + float(CORRIDOR_RHO_LIN) * slack + float(CORRIDOR_RHO_QUAD) * slack * slack
    if OBSTACLES and NX >= 2:
        obs = ca.SX.sym("s_obs", len(OBSTACLES), horizon + 1)
        extra_decision.append(ca.vec(obs))
        for stage in range(horizon + 1):
            for index, circle in enumerate(OBSTACLES):
                cx = float(circle[0]) + (float(circle[4]) if len(circle) > 4 else 0.0) * stage * float(dt)
                cy = float(circle[1]) + (float(circle[5]) if len(circle) > 5 else 0.0) * stage * float(dt)
                dx = state_nodes[0, stage] - cx
                dy = state_nodes[1, stage] - cy
                base_radius = float(circle[2]) + float(circle[3] if len(circle) > 3 else 0.0)
                radius = base_radius if tighten is None else base_radius + tighten
                gap = radius * radius - dx * dx - dy * dy
                slack = obs[index, stage]
                defects.append(gap - slack)
                equality.append(False)
                lower.append(float("-inf"))
                upper.append(0.0)
                cost = cost + float(OBSTACLE_RHO_LIN) * slack + float(OBSTACLE_RHO_QUAD) * slack * slack
    if SAFE_CORRIDORS:
        safe_A = ca.SX.sym("safe_A", N_SAFE * SAFE_DIM, horizon + 1)
        safe_b = ca.SX.sym("safe_b", N_SAFE, horizon + 1)
        safe_s = ca.SX.sym("safe_s", N_SAFE, horizon + 1)
        extra_decision.append(ca.vec(safe_s))
        for stage in range(horizon + 1):
            position = state_nodes[:SAFE_DIM, stage]
            rows = ca.reshape(safe_A[:, stage], N_SAFE, SAFE_DIM)
            violation = ca.mtimes(rows, position) - safe_b[:, stage]
            for index in range(N_SAFE):
                slack = safe_s[index, stage]
                defects.append(violation[index] - slack)
                equality.append(False)
                lower.append(float("-inf"))
                upper.append(0.0)
                cost = cost + 2.0e4 * slack + 5.0e3 * slack * slack
    if extra_decision:
        decision = ca.vertcat(ca.vec(state_nodes), ca.vec(input_nodes), ca.vec(slack_nodes), *extra_decision)
    else:
        decision = ca.vertcat(ca.vec(state_nodes), ca.vec(input_nodes), ca.vec(slack_nodes))
    parameter = ca.vertcat(
        state0,
        ca.vec(state_ref),
        ca.vec(input_ref),
        ca.vec(disturbance_ref),
        input_prev,
        ca.vec(stage_weight),
        ca.vec(input_weight),
        ca.vec(slew_weight),
        ca.vec(terminal_weight),
        penalty_l1,
        penalty_l2,
    )
    if state_bias is not None:
        parameter = ca.vertcat(parameter, state_bias)
    if tighten is not None:
        parameter = ca.vertcat(parameter, tighten)
    if SAFE_CORRIDORS:
        parameter = ca.vertcat(parameter, ca.vec(safe_A), ca.vec(safe_b))
    tol = 1.0e-5 if nonlinear else 1.0e-6
    acceptable = 1.0e-4 if nonlinear else 1.0e-5
    options = {
        "ipopt": {
            "max_iter": max_iter,
            "max_cpu_time": timeout_s,
            "max_wall_time": timeout_s,
            "tol": tol,
            "acceptable_tol": acceptable,
            "acceptable_constr_viol_tol": acceptable,
            "acceptable_iter": 5,
            "constr_viol_tol": min(1e-6, tol),
            "print_level": 0,
            "sb": "yes",
            "mu_strategy": "adaptive",
            "nlp_scaling_method": "gradient-based",
            "linear_solver": "mumps",
            "warm_start_init_point": "yes",
            "mu_init": 1e-4,
            "warm_start_bound_push": 1e-6,
            "warm_start_mult_bound_push": 1e-6,
        },
        "print_time": False,
        "error_on_fail": False,
        "expand": True,
        "equality": equality,
    }
    solver = ca.nlpsol(
        "exported_mpc",
        "ipopt",
        {"x": decision, "f": cost, "g": ca.vertcat(*defects), "p": parameter},
        options,
    )
    n_state_decision = n_state * (horizon + 1)
    n_input_decision = n_input * horizon
    span = float(np.max(np.abs(np.asarray(x_max) - np.asarray(x_min))))
    slack_cap = max(1.0e6, 10.0 * span)
    lower_parts = [
        np.full(n_state_decision, -np.inf),
        np.tile(u_min, horizon),
        np.zeros(n_state_decision),
    ]
    upper_parts = [
        np.full(n_state_decision, np.inf),
        np.tile(u_max, horizon),
        np.full(n_state_decision, slack_cap),
    ]
    extra_count = _spatial_slack_count()
    if extra_count:
        lower_parts.append(np.zeros(extra_count))
        upper_parts.append(np.full(extra_count, slack_cap))
    lower_x = np.concatenate(lower_parts)
    upper_x = np.concatenate(upper_parts)
    return solver, lower_x, upper_x, np.asarray(lower, dtype=float), np.asarray(upper, dtype=float)


def _wrap_angle(angle):
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _as_bool(value):
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def velocity_message_fields(command, stamped, frame, ackermann_twist_mode=None):
    """Numbers that go on Twist or TwistStamped. Smoke tests call this without ROS."""

    command = np.asarray(command, dtype=float).reshape(-1)
    linear_x = float(command[0]) if command.size else 0.0
    raw_u1 = float(command[1]) if command.size > 1 else 0.0
    mode = str(
        ackermann_twist_mode
        if ackermann_twist_mode is not None
        else globals().get("ACKERMANN_TWIST_MODE", "yaw_rate")
    )
    if PLANT_ID == "ackermann" and command.size > 1 and mode != "steering_angle":
        wb = max(1.0e-6, float(globals().get("WHEELBASE", 0.3) or 0.3))
        kus = max(0.0, float(globals().get("UNDERSTEER_GRADIENT", 0.0) or 0.0))
        angular_z = linear_x * math.tan(raw_u1) / (wb * (1.0 + kus * linear_x * linear_x))
    else:
        angular_z = raw_u1
    return {
        "type": "TwistStamped" if stamped else "Twist",
        "frame_id": str(frame or "base_link"),
        "linear_x": linear_x,
        "angular_z": angular_z,
    }


def apply_safety_hook(command, state):
    """hooks.pre_command_safety_check. A missing module leaves the command unchanged."""

    command = np.asarray(command, dtype=float).reshape(NU)
    try:
        from autotunempc_sample import hooks
    except Exception:
        return command
    try:
        checked = hooks.pre_command_safety_check(command, state)
    except Exception:
        return command
    return finite_command(checked, command)


def apply_message_hook(command, message, stamped):
    try:
        from autotunempc_sample import hooks
    except Exception:
        return message
    try:
        updated = hooks.map_control_to_msg(command, message, stamped)
    except Exception:
        return message
    return message if updated is None else updated


def unwrap_reference(state, reference):
    """Keep a heading reference within +/- pi of the measured heading."""

    state = np.asarray(state, dtype=float).reshape(NX)
    reference = np.array(np.asarray(reference, dtype=float).reshape(NX), copy=True)
    if HEADING_INDEX >= 0:
        index = int(HEADING_INDEX)
        reference[index] = state[index] + _wrap_angle(reference[index] - state[index])
    return reference


def _shift_guess(previous, state0):
    """Slide the last horizon forward one step and pin the measured state."""

    n_state = NX * (horizon + 1)
    n_input = NU * horizon
    states = np.asarray(previous[:n_state], dtype=float).reshape((NX, horizon + 1), order="F")
    inputs = np.asarray(previous[n_state:n_state + n_input], dtype=float).reshape((NU, horizon), order="F")
    tail = np.asarray(previous[n_state + n_input:], dtype=float)
    slack_count = NX * (horizon + 1)
    slacks = tail[:slack_count].reshape((NX, horizon + 1), order="F")
    rest = tail[slack_count:]
    states = np.concatenate([states[:, 1:], states[:, -1:]], axis=1)
    states[:, 0] = np.asarray(state0, dtype=float).reshape(NX)
    inputs = np.concatenate([inputs[:, 1:], inputs[:, -1:]], axis=1)
    slacks = np.concatenate([slacks[:, 1:], slacks[:, -1:]], axis=1)
    packed = [_pack(states), _pack(inputs), _pack(slacks)]
    if rest.size:
        packed.append(rest)
    return np.concatenate(packed)


def finite_command(candidate, previous):
    """A finite command of length NU, else the previous finite command, else zeros."""

    command = None
    try:
        command = np.asarray(candidate, dtype=float).reshape(NU)
    except (TypeError, ValueError):
        command = None
    if command is not None and np.all(np.isfinite(command)):
        return command
    held = np.zeros(NU) if previous is None else np.asarray(previous, dtype=float).reshape(NU)
    if not np.all(np.isfinite(held)):
        held = np.zeros(NU)
    return held


def filter_twist(previous, sample, jump=8.0, alpha=0.35):
    """Reject a velocity spike, then low-pass the sample that remains."""

    sample = np.asarray(sample, dtype=float).reshape(-1)
    if previous is None or np.shape(previous) != np.shape(sample) or not np.all(np.isfinite(previous)):
        return sample.copy()
    if not np.all(np.isfinite(sample)):
        return np.array(previous, dtype=float, copy=True)
    if float(np.linalg.norm(sample - previous)) > float(jump):
        return np.array(previous, dtype=float, copy=True)
    blend = float(alpha)
    return (1.0 - blend) * np.asarray(previous, dtype=float) + blend * sample


def command_after_watchdog(now, last_odom, limit, command):
    """Zero velocity, or hover thrust, when odometry is missing or stale."""

    command = finite_command(command, np.zeros(NU))
    if last_odom is None or (float(now) - float(last_odom)) > float(limit):
        if HOVER_SAFE:
            return np.array(HOVER_COMMAND, dtype=float).reshape(NU)
        return np.zeros(NU)
    return command


def recovery_command(command, stopped):
    """After the fallback limit, a quad hovers. Every other plant publishes zeros."""

    if HOVER_SAFE and stopped:
        return np.array(HOVER_COMMAND, dtype=float).reshape(NU)
    return np.asarray(command, dtype=float).reshape(NU)


def fallback_command(command, failed, count, limit):
    """Hold a failed command for at most ``limit`` steps, then publish zeros.

    A recovered solve resets the count. The returned command is always finite.
    """

    command = finite_command(command, np.zeros(NU))
    if not failed:
        return command, 0, False
    count = int(count) + 1
    if count <= max(0, int(limit)):
        return command, count, False
    return np.zeros(NU), count, True


def safe_command(controller, state, reference, previous, state_bias=None):
    """One IPOPT step. Invalid state, infeasible, NaN, and exceptions hold the last finite command."""

    previous = np.zeros(NU) if previous is None else np.asarray(previous, dtype=float).reshape(NU)
    if not np.all(np.isfinite(previous)):
        previous = np.zeros(NU)
    try:
        checked_state = np.asarray(state, dtype=float).reshape(NX)
    except (TypeError, ValueError):
        return previous.copy(), {"success": False, "fallback": "invalid_state", "status": "InvalidState"}
    if not np.all(np.isfinite(checked_state)):
        return previous.copy(), {"success": False, "fallback": "invalid_state", "status": "NonFiniteState"}
    try:
        if state_bias is None:
            command, info = controller.step(checked_state, reference, previous)
        else:
            command, info = controller.step(checked_state, reference, previous, state_bias)
    except Exception as exc:
        return previous.copy(), {"success": False, "fallback": "exception", "status": type(exc).__name__}
    info = info if isinstance(info, dict) else {}
    command = np.asarray(command, dtype=float).reshape(NU)
    if bool(info.get("success")) and np.all(np.isfinite(command)):
        return command, info
    return previous.copy(), {
        "success": False,
        "fallback": "infeasible",
        "status": str(info.get("status") or ""),
        "solve_time_s": float(info.get("solve_time_s") or 0.0),
    }


class FieldController(MPCController):
    """MPCController plus a shifted warm start and a wrapped heading reference."""

    def __init__(self):
        super().__init__()
        self._warm = None
        self._plan_window = None
        if SAFE_CORRIDORS:
            self._safe_A = np.zeros((N_SAFE * SAFE_DIM, horizon + 1))
            self._safe_b = np.full((N_SAFE, horizon + 1), 1.0e6)

    def update_input_bounds(self, lo_u, hi_u):
        lo = np.asarray(lo_u, dtype=float).reshape(NU)
        hi = np.asarray(hi_u, dtype=float).reshape(NU)
        if np.all(np.isfinite(lo)) and np.all(np.isfinite(hi)) and np.all(lo <= hi):
            start = NX * (horizon + 1)
            end = start + NU * horizon
            self._lower_x = np.array(self._lower_x, dtype=float, copy=True)
            self._upper_x = np.array(self._upper_x, dtype=float, copy=True)
            self._lower_x[start:end] = np.tile(lo, horizon)
            self._upper_x[start:end] = np.tile(hi, horizon)

    def step(self, x0, x_ref, u_prev=None, state_bias=None):
        state0 = np.asarray(x0, dtype=float).reshape(NX)
        reference = unwrap_reference(state0, x_ref)
        previous = np.array(globals().get("HOVER_COMMAND", np.zeros(NU)), dtype=float).reshape(NU) if u_prev is None else np.asarray(u_prev, dtype=float).reshape(NU)
        disturbance = np.asarray(d_hat, dtype=float).reshape(ND)
        if self._delay:
            state0, previous = _advance_delay(self._flow, state0, disturbance, self._delay)
            reference = unwrap_reference(state0, x_ref)
        plan_window = getattr(self, "_plan_window", None)
        if plan_window is not None:
            state_rows = np.asarray(plan_window[0], dtype=float)
            input_rows = np.asarray(plan_window[1], dtype=float)
            xs = np.asarray(state_rows[-1], dtype=float)
            us = np.asarray(input_rows[0], dtype=float)
        else:
            preview_pair = _horizon_preview(int(getattr(self, "_preview_step", 0) or 0), state0, float(getattr(self, "_preview_arc", 0.0) or 0.0))
            if preview_pair is None:
                if nonlinear:
                    xs, us, ok = _solve_steady(self._steady, self._flow, reference, disturbance)
                else:
                    xs, us, ok = _equilibrium_linear(reference, disturbance)
                if not ok:
                    xs = reference
                    us = np.zeros(NU)
                state_rows = np.tile(xs, (horizon + 1, 1))
                input_rows = np.tile(us, (horizon, 1))
            else:
                state_rows = np.asarray(preview_pair[0], dtype=float)
                input_rows = np.asarray(preview_pair[1], dtype=float)
                self._preview_arc = float(preview_pair[2])
                xs = np.asarray(state_rows[-1], dtype=float)
                us = np.asarray(input_rows[0], dtype=float)
        forecast = np.tile(disturbance, (horizon, 1))
        parameter = np.concatenate(
            [
                state0,
                _pack(state_rows.T),
                _pack(input_rows.T),
                _pack(forecast.T),
                previous,
                _pack(Q),
                _pack(R),
                _pack(Rd),
                _pack(Qf),
                np.array([slack_l1, slack_l2], dtype=float),
            ]
        )
        parameter = _with_bias(parameter, state_bias)
        if ROBUST_MARGIN_TIGHTENING:
            parameter = np.concatenate([parameter, np.array([_tightening_pad(state_bias)], dtype=float)])
        if SAFE_CORRIDORS:
            parameter = np.concatenate(
                [
                    parameter,
                    np.asfortranarray(self._safe_A).reshape(-1, order="F"),
                    np.asfortranarray(self._safe_b).reshape(-1, order="F"),
                ]
            )
        cold = _feasible_guess(self._flow, state0, input_rows, forecast, previous)
        guess = cold
        if self._warm is not None and np.asarray(self._warm).size == cold.size:
            try:
                guess = _shift_guess(self._warm, state0)
            except Exception:
                guess = cold
        guess = _seed_obstacle_bypass(guess, state0, xs, previous)
        started = time.perf_counter()
        try:
            solved = self._solver(
                x0=guess,
                lbx=self._lower_x,
                ubx=self._upper_x,
                lbg=self._lower_g,
                ubg=self._upper_g,
                p=parameter,
            )
        except Exception:
            self._warm = None
            solved = self._solver(
                x0=_seed_obstacle_bypass(cold, state0, xs, previous),
                lbx=self._lower_x,
                ubx=self._upper_x,
                lbg=self._lower_g,
                ubg=self._upper_g,
                p=parameter,
            )
        elapsed = time.perf_counter() - started
        stats = self._solver.stats()
        decision = np.asarray(solved["x"], dtype=float).reshape(-1)
        if decision.size == cold.size and np.all(np.isfinite(decision)):
            self._warm = decision
        state_count = NX * (horizon + 1)
        input_flat = decision[state_count : state_count + NU * horizon]
        u0 = finite_command(input_flat[:NU], previous)
        control_horizon = None
        if input_flat.size == NU * horizon and np.all(np.isfinite(input_flat)):
            control_horizon = np.array(input_flat, dtype=float).reshape((NU, horizon), order="F").T
        prediction = None
        if decision.size >= state_count and np.all(np.isfinite(decision[:state_count])):
            prediction = np.array(decision[:state_count], dtype=float).reshape((NX, horizon + 1), order="F").T
        info = {
            "status": stats.get("return_status"),
            "success": bool(stats.get("success") and np.all(np.isfinite(u0))),
            "solve_time_s": elapsed,
            "iter_count": stats.get("iter_count"),
            "prediction": prediction,
            "control_horizon": control_horizon,
        }
        if self._delay:
            _push_delay(self._delay, u0)
        return u0, info


def _load_ros():
    import rclpy
    import rclpy.node
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry, Path
    return rclpy, Twist, Odometry, Path, PoseStamped


def _yaw_from_quaternion(quat):
    qx = float(quat.x)
    qy = float(quat.y)
    qz = float(quat.z)
    qw = float(quat.w)
    norm_sq = qx * qx + qy * qy + qz * qz + qw * qw
    if not math.isfinite(norm_sq) or norm_sq < 1.0e-6:
        return math.nan
    sin_yaw = 2.0 * (qw * qz + qx * qy)
    cos_yaw = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(sin_yaw, cos_yaw)


def _pose_into(state, reference, pose):
    updated = np.array(reference, dtype=float, copy=True)
    if NX >= 1:
        updated[0] = float(pose.position.x)
    if NX >= 2:
        updated[1] = float(pose.position.y)
    if NX >= 3:
        updated[2] = _yaw_from_quaternion(pose.orientation)
    return unwrap_reference(state, updated)


def main():
    rclpy, Twist, Odometry, Path, PoseStamped = _load_ros()
    try:
        from geometry_msgs.msg import Point as _Point
        from std_msgs.msg import String as _String
        from visualization_msgs.msg import Marker as _Marker, MarkerArray as _MarkerArray
    except Exception:
        _Point = None
        _String = None
        _Marker = None
        _MarkerArray = None
    try:
        from diagnostic_msgs.msg import DiagnosticArray as _DiagArray, DiagnosticStatus as _DiagStatus, KeyValue as _KeyValue
    except Exception:
        _DiagArray = None
        _DiagStatus = None
        _KeyValue = None

    from autotunempc_sample.field_guards import (
        HEALTH_BLOCKED,
        HEALTH_ESTOP,
        HEALTH_ODOM_TIMEOUT,
        HEALTH_OK,
        HEALTH_SHIFTED_FALLBACK,
        OdomWatchdog,
        ShiftedHorizonFallback,
        _slew_toward,
        format_health_payload,
    )

    class MpcNode(rclpy.node.Node):
        """/odom and /plan in, /cmd_vel and /mpc/health out. Watchdog + shifted-horizon fallback."""

        def __init__(self):
            super().__init__("mpc_controller")
            self.declare_parameter("odom_timeout_s", 0.15)
            self.declare_parameter("odom_recovery_samples", 3)
            self.declare_parameter("odom_qos", "sensor_data")
            self.declare_parameter("max_fallback_steps", int(MAX_FALLBACK_STEPS))
            self.declare_parameter("solve_overrun_s", 0.0)
            self.declare_parameter("health_topic", "/mpc/health")
            self.declare_parameter("odom_topic", "/odom")
            self.declare_parameter("path_topic", "/plan")
            self.declare_parameter("cmd_vel_topic", "/cmd_vel")
            self.declare_parameter("enable_stamped_cmd_vel", bool(ENABLE_STAMPED_CMD_VEL))
            self.declare_parameter("ackermann_twist_mode", str(globals().get("ACKERMANN_TWIST_MODE", "yaw_rate")))
            self.declare_parameter("cmd_vel_frame_id", str(CMD_VEL_FRAME_ID))
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("global_frame", "map")
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("transform_tolerance", 0.2)
            if not self.has_parameter("use_sim_time"):
                self.declare_parameter("use_sim_time", False)
            self.declare_parameter("observer_gain", float(OBSERVER_GAIN))
            self.declare_parameter("d_hat_lpf_cutoff_hz", float(D_HAT_LPF_CUTOFF_HZ))
            self.declare_parameter("d_hat_lpf_alpha", 0.0)
            self.declare_parameter("d_hat_max", 0.0)
            self.declare_parameter("transport_delay_s", 0.0)
            self.declare_parameter("goal_pos_tol", 0.035)
            self.declare_parameter("goal_yaw_tol", 0.08)
            self.declare_parameter("goal_reengage_factor", 1.5)
            self._limit = float(self.get_parameter("odom_timeout_s").value)
            self._odom_recovery_samples = max(1, int(self.get_parameter("odom_recovery_samples").value))
            self._max_fallback = max(0, int(self.get_parameter("max_fallback_steps").value))
            self._solve_overrun_s = max(0.0, float(self.get_parameter("solve_overrun_s").value))
            self._fallback_count = 0
            self._watchdog = OdomWatchdog(
                timeout_s=self._limit,
                recovery_samples=self._odom_recovery_samples,
            )
            self._fallback = ShiftedHorizonFallback()
            self._health_state = HEALTH_ODOM_TIMEOUT
            self._health_reason = "waiting_for_odom"
            self._solve_ms_window = []
            self._wcet_ms = 0.0
            self._stamped = bool(self.get_parameter("enable_stamped_cmd_vel").value)
            self._ackermann_twist_mode = str(self.get_parameter("ackermann_twist_mode").value or "yaw_rate")
            self._delta_act_est = 0.0
            self._last_delta_cmd = 0.0
            self._last_lag_odom_s = None
            base_frame = str(self.get_parameter("base_frame").value) or "base_link"
            self._frame_id = str(self.get_parameter("cmd_vel_frame_id").value) or base_frame
            self._u_min_live = np.array(u_min, dtype=float).reshape(NU)
            self._u_max_live = np.array(u_max, dtype=float).reshape(NU)
            self.declare_parameter("u_min", [float(value) for value in self._u_min_live])
            self.declare_parameter("u_max", [float(value) for value in self._u_max_live])
            self._u_min_live = np.asarray(self.get_parameter("u_min").value, dtype=float).reshape(NU)
            self._u_max_live = np.asarray(self.get_parameter("u_max").value, dtype=float).reshape(NU)
            self._controller = FieldController()
            self._controller.update_input_bounds(self._u_min_live, self._u_max_live)
            self.declare_parameter("solver_backend", "ipopt")
            self.declare_parameter("codegen", False)
            self.declare_parameter("control_rate_hz", 0.0)
            self._rt = None
            self._ticks = 0
            self._twist = None
            self._odom_warn_s = None
            self._last_timer_s = None
            self._tf_buffer = None
            self._tf_listener = None
            try:
                import tf2_ros

                self._tf_buffer = tf2_ros.Buffer()
                self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
            except Exception:
                self._tf_buffer = None
                self._tf_listener = None
            from autotunempc_sample.exported_plant import PLANT
            from autotunempc_sample.offset_free import OffsetFreePredictor
            self._plant = PLANT(build_f_disc())
            lpf_alpha = float(self.get_parameter("d_hat_lpf_alpha").value)
            d_hat_cap = float(self.get_parameter("d_hat_max").value)
            self._offset = OffsetFreePredictor(
                self._plant,
                int(ACTUATOR_DELAY_STEPS),
                observe=bool(ENABLE_DISTURBANCE_OBSERVER) or int(ACTUATOR_DELAY_STEPS) > 0,
                gain=float(self.get_parameter("observer_gain").value),
                heading=int(HEADING_INDEX) if int(HEADING_INDEX) >= 0 else None,
                lpf_cutoff_hz=float(self.get_parameter("d_hat_lpf_cutoff_hz").value),
                lpf_alpha=None if lpf_alpha <= 0.0 else lpf_alpha,
                d_hat_max=None if d_hat_cap <= 0.0 else d_hat_cap,
            )
            self._transport_delay_s = max(0.0, float(self.get_parameter("transport_delay_s").value))
            self._goal_pos_tol = max(0.0, float(self.get_parameter("goal_pos_tol").value))
            self._goal_yaw_tol = max(0.0, float(self.get_parameter("goal_yaw_tol").value))
            self._goal_reengage = max(1.0, float(self.get_parameter("goal_reengage_factor").value))
            self._goal_latched = False
            self._last_solve_s = 0.0
            self._controller._delay = []
            delay_steps = int(ACTUATOR_DELAY_STEPS)
            self.declare_parameter("actuator_delay_steps", delay_steps)
            delay_steps = int(self.get_parameter("actuator_delay_steps").value)
            if delay_steps < 0:
                delay_steps = 0
            if delay_steps > 5:
                delay_steps = 5
            self._controller._delay = [np.zeros(NU) for _ in range(delay_steps)]
            self._x = np.array(x0, dtype=float).reshape(NX)
            self._u_prev = np.array(u_prev, dtype=float).reshape(NU)
            self._x_ref = np.array(x_ref, dtype=float).reshape(NX)
            self._bias = np.zeros(NX)
            self._x_prev = None
            self._u_applied = None
            self._odom_seen = None
            self.declare_parameter("accel_topic", "/mpc/accel_cmd")
            self.declare_parameter("odometry_kind", "nav_msgs")
            self._accel = None
            self._attitude = None
            self._thrust_pub = None
            odom_topic = str(self.get_parameter("odom_topic").value)
            odom_qos = _sensor_data_qos(self.get_parameter("odom_qos").value)
            if HOVER_SAFE and str(self.get_parameter("odometry_kind").value) == "px4":
                try:
                    from px4_msgs.msg import VehicleOdometry
                    self.create_subscription(VehicleOdometry, odom_topic, self._on_px4, odom_qos)
                except ImportError:
                    self.get_logger().warning("px4_msgs is not installed; subscribing nav_msgs/Odometry. Set odom_topic to /fmu/out/vehicle_odometry after installing px4_msgs.")
                    self.create_subscription(Odometry, odom_topic, self._on_odom, odom_qos)
            else:
                self.create_subscription(Odometry, odom_topic, self._on_odom, odom_qos)
            self.create_subscription(Path, str(self.get_parameter("path_topic").value), self._on_path, 10)
            self.create_subscription(PoseStamped, "/goal_pose", self._on_goal, 10)
            self.create_subscription(Path, "/mpc/planned_path", self._on_planned, 10)
            from std_msgs.msg import Bool, Float64, Float64MultiArray
            self.create_subscription(Bool, "/mpc/plan_ok", self._on_plan_ok, 10)
            if SAFE_CORRIDORS:
                self.create_subscription(Float64MultiArray, "/mpc/corridors", self._on_corridors, 10)
            self._path_poses = []
            self._plan_ok = True
            self._trail_pts = []
            init_backend = str(self.get_parameter("solver_backend").value)
            if init_backend in ("sqp_rti", "fatrop") or _as_bool(self.get_parameter("codegen").value):
                self._ensure_rt_solver(init_backend)
            self._last_prediction = None
            self._last_bias = np.zeros(NX)
            self._solve_ms_ema = None
            self._scenario_name = "LIVE MPC"
            if _String is not None:
                self.create_subscription(_String, "/mpc/scenario_name", self._on_scenario_name, 10)
            topic = str(self.get_parameter("cmd_vel_topic").value)
            if self._stamped:
                from geometry_msgs.msg import TwistStamped
                self._stamp_type = TwistStamped
                self._cmd = self.create_publisher(TwistStamped, topic, 10)
            else:
                self._stamp_type = None
                self._cmd = self.create_publisher(Twist, topic, 10)
            self._horizon_pub = self.create_publisher(Path, "/mpc/horizon", 10)
            health_topic = str(self.get_parameter("health_topic").value) or "/mpc/health"
            self._health_pub = (
                self.create_publisher(_String, health_topic, 10)
                if _String is not None
                else None
            )
            self._diag_pub = (
                self.create_publisher(_DiagArray, "/diagnostics", 10)
                if _DiagArray is not None
                else None
            )
            self._visuals_pub = (
                self.create_publisher(_MarkerArray, "/mpc/visuals", 10)
                if _MarkerArray is not None
                else None
            )
            if HOVER_SAFE:
                from geometry_msgs.msg import AccelStamped
                self._accel = self.create_publisher(AccelStamped, str(self.get_parameter("accel_topic").value), 10)
                try:
                    from px4_msgs.msg import VehicleAttitudeSetpoint, VehicleThrustSetpoint
                    self._attitude = self.create_publisher(VehicleAttitudeSetpoint, "/fmu/in/vehicle_attitude_setpoint", 10)
                    self._thrust_pub = self.create_publisher(VehicleThrustSetpoint, "/fmu/in/vehicle_thrust_setpoint", 10)
                    self._attitude_type = VehicleAttitudeSetpoint
                    self._thrust_type = VehicleThrustSetpoint
                except ImportError:
                    self._attitude_type = None
                    self._thrust_type = None
            rate = float(self.get_parameter("control_rate_hz").value)
            period = float(dt) if rate < 5.0 else 1.0 / min(50.0, rate)
            self._period = float(period)
            self.add_on_set_parameters_callback(self._on_set_parameters)
            self.create_timer(period, self._on_timer)

        def _on_set_parameters(self, updates):
            from rcl_interfaces.msg import SetParametersResult

            for item in updates:
                if item.name == "odom_timeout_s":
                    self._limit = max(1.0e-3, float(item.value))
                    self._watchdog.timeout_s = self._limit
                elif item.name == "odom_recovery_samples":
                    self._odom_recovery_samples = max(1, int(item.value))
                    self._watchdog.recovery_samples = self._odom_recovery_samples
                elif item.name == "solve_overrun_s":
                    self._solve_overrun_s = max(0.0, float(item.value))
                elif item.name == "max_fallback_steps":
                    self._max_fallback = max(0, int(item.value))
                elif item.name == "observer_gain" and self._offset.observer is not None:
                    self._offset.observer.gain = float(item.value)
                elif item.name == "transport_delay_s":
                    self._transport_delay_s = max(0.0, float(item.value))
                elif item.name == "goal_pos_tol":
                    self._goal_pos_tol = max(0.0, float(item.value))
                elif item.name == "goal_yaw_tol":
                    self._goal_yaw_tol = max(0.0, float(item.value))
                elif item.name == "goal_reengage_factor":
                    self._goal_reengage = max(1.0, float(item.value))
                elif item.name == "ackermann_twist_mode":
                    self._ackermann_twist_mode = str(item.value or "yaw_rate")
                elif item.name == "d_hat_lpf_cutoff_hz" and self._offset.observer is not None:
                    from autotunempc_sample.offset_free import observer_lpf_alpha
                    self._offset.observer.lpf_alpha = observer_lpf_alpha(float(dt), float(item.value), None)
                elif item.name == "d_hat_max" and self._offset.observer is not None:
                    self._offset.observer.d_hat_max = None if float(item.value) <= 0.0 else float(item.value)
                elif item.name == "u_min" and list(item.value):
                    self._u_min_live = np.asarray(item.value, dtype=float).reshape(NU)
                    self._controller.update_input_bounds(self._u_min_live, self._u_max_live)
                    if self._rt not in (None, False):
                        self._rt.update_input_bounds(self._u_min_live, self._u_max_live)
                elif item.name == "u_max" and list(item.value):
                    self._u_max_live = np.asarray(item.value, dtype=float).reshape(NU)
                    self._controller.update_input_bounds(self._u_min_live, self._u_max_live)
                    if self._rt not in (None, False):
                        self._rt.update_input_bounds(self._u_min_live, self._u_max_live)
            return SetParametersResult(successful=True)

        def _ensure_rt_solver(self, backend):
            if self._rt is None:
                try:
                    from autotunempc_sample.exported_plant import PLANT
                    from autotunempc_sample.rt_solver import RealTimeSolver
                    chosen = backend if backend in ("sqp_rti", "fatrop") else "ipopt"
                    self._rt = RealTimeSolver(
                        PLANT(build_f_disc()),
                        horizon=min(12, int(horizon)),
                        backend=chosen,
                        codegen=_as_bool(self.get_parameter("codegen").value),
                        stage_weight=Q,
                        input_weight=R,
                        slew_weight=Rd,
                        terminal_weight=Qf,
                        cross_weight=N_CROSS,
                        output_rate_weight=OUTPUT_RATE_W,
                        pv_lin_x=PV_LIN_X,
                        pv_lin_u=PV_LIN_U,
                        pv_lin_xf=PV_LIN_XF,
                        n_half=int(N_SAFE) if SAFE_CORRIDORS else None,
                    )
                    self._rt.update_input_bounds(self._u_min_live, self._u_max_live)
                except Exception as exc:
                    self.get_logger().error("real-time solver unavailable: %s" % exc)
                    self._rt = False
            return self._rt

        def _rt_step(self, reference, backend, solve_state=None, solve_prev=None, solve_bias=None):
            self._ensure_rt_solver(backend)
            if self._rt is False:
                return safe_command(
                    self._controller,
                    self._x if solve_state is None else solve_state,
                    reference,
                    self._u_prev if solve_prev is None else solve_prev,
                    solve_bias if solve_bias is not None else (self._bias if ENABLE_DISTURBANCE_OBSERVER else None),
                )
            state = self._x if solve_state is None else solve_state
            prev_u = self._u_prev if solve_prev is None else solve_prev
            rt_ref = reference
            rt_u_ref = None
            plan_window = getattr(self._controller, "_plan_window", None)
            if plan_window is not None:
                rt_h = int(self._rt.horizon)
                s_rows = np.asarray(plan_window[0], dtype=float)
                u_rows = np.asarray(plan_window[1], dtype=float)
                if s_rows.ndim == 2 and s_rows.shape[0] >= 1 and s_rows.shape[1] == NX:
                    if s_rows.shape[0] >= rt_h + 1:
                        rt_ref = s_rows[: rt_h + 1]
                    else:
                        pad = np.repeat(s_rows[-1:], rt_h + 1 - s_rows.shape[0], axis=0)
                        rt_ref = np.vstack([s_rows, pad])
                if u_rows.ndim == 2 and u_rows.shape[0] >= 1 and u_rows.shape[1] == NU:
                    if u_rows.shape[0] >= rt_h:
                        rt_u_ref = u_rows[:rt_h]
                    else:
                        pad_u = np.repeat(u_rows[-1:], rt_h - u_rows.shape[0], axis=0)
                        rt_u_ref = np.vstack([u_rows, pad_u])
            corridors = (self._controller._safe_A, self._controller._safe_b) if SAFE_CORRIDORS else None
            result = self._rt.solve(
                state,
                rt_ref,
                prev_u,
                corridors,
                state_bias=solve_bias,
                input_reference=rt_u_ref,
            )
            if not result.success:
                self._rt.reset_warm_start()
            prediction = None if result.state_prediction is None else np.asarray(result.state_prediction, dtype=float)
            ctrl_h = None if getattr(result, "control_horizon", None) is None else np.asarray(result.control_horizon, dtype=float)
            return np.asarray(result.u0, dtype=float), {
                "success": bool(result.success),
                "status": str(getattr(result, "status", "") or ""),
                "prediction": prediction,
                "control_horizon": ctrl_h,
                "solve_time_s": float(getattr(result, "solve_time_ms", 0.0) or 0.0) * 1.0e-3,
            }

        def _warn_stale(self, now, text):
            if self._odom_warn_s is None or float(now) - float(self._odom_warn_s) >= 1.0:
                self.get_logger().warning(text, throttle_duration_sec=1.0)
                self._odom_warn_s = float(now)

        def _fill_navigation(self, x, y, z, vx, vy, vz):
            self._x[0] = float(x)
            self._x[1] = float(y)
            if NX >= 3:
                self._x[2] = float(z)
            filtered = filter_twist(self._twist, [vx, vy, vz])
            self._twist = filtered
            if NX >= 6:
                self._x[3] = float(filtered[0])
                self._x[4] = float(filtered[1])
                self._x[5] = float(filtered[2])
            if NX >= 2:
                px, py = float(self._x[0]), float(self._x[1])
                if not self._trail_pts or math.hypot(px - self._trail_pts[-1][0], py - self._trail_pts[-1][1]) >= 0.03:
                    self._trail_pts.append((px, py))
                    if len(self._trail_pts) > 600:
                        self._trail_pts = self._trail_pts[-600:]

        def _clock_s(self):
            # Node clock follows use_sim_time. time.monotonic() does not.
            return float(self.get_clock().now().nanoseconds) * 1.0e-9

        def _mark_odom(self, stamp):
            stamped = _stamp_seconds(stamp)
            seen = stamped if stamped > 0.0 else self._clock_s()
            self._odom_seen = seen
            return seen

        def _on_odom(self, msg):
            stamped = _stamp_seconds(msg.header.stamp)
            stamp_s = stamped if stamped > 0.0 else self._clock_s()
            if HOVER_SAFE and NX >= 6:
                pose = msg.pose.pose.position
                vel = msg.twist.twist.linear
                if not self._watchdog.on_odom(stamp_s, [pose.x, pose.y, pose.z], [vel.x, vel.y, vel.z]):
                    self._warn_stale(stamp_s, "rejected invalid or spiked /odom sample")
                    return
                self._odom_seen = stamp_s
                self._fill_navigation(pose.x, pose.y, pose.z, vel.x, vel.y, vel.z)
                return
            pose = msg.pose.pose
            yaw = _yaw_from_quaternion(pose.orientation)
            twist = msg.twist.twist
            if not self._watchdog.on_odom(
                stamp_s,
                [pose.position.x, pose.position.y, yaw],
                [twist.linear.x, twist.linear.y, twist.angular.z],
            ):
                self._warn_stale(stamp_s, "rejected invalid or spiked /odom sample")
                return
            self._odom_seen = stamp_s
            if NX >= 1:
                self._x[0] = float(pose.position.x)
            if NX >= 2:
                self._x[1] = float(pose.position.y)
            if NX >= 3:
                self._x[2] = yaw
            filtered = filter_twist(self._twist, [twist.linear.x, twist.linear.y, twist.angular.z])
            self._twist = filtered
            if NX >= 6:
                self._x[3] = float(filtered[0])
                self._x[4] = float(filtered[1])
                self._x[5] = float(filtered[2])
            elif PLANT_ID == "ackermann" and NX == 5:
                dt_lag = (
                    float(dt)
                    if self._last_lag_odom_s is None
                    else min(0.5, max(0.0, float(stamp_s - self._last_lag_odom_s)))
                )
                tau_d = float(globals().get("ACKERMANN_TAU_DELTA", 0.0) or 0.0)
                if tau_d <= 1.0e-6:
                    self._delta_act_est = float(self._last_delta_cmd)
                elif dt_lag > 0.0:
                    alpha_d = math.exp(-dt_lag / tau_d)
                    self._delta_act_est = alpha_d * self._delta_act_est + (1.0 - alpha_d) * self._last_delta_cmd
                self._last_lag_odom_s = stamp_s
                self._x[3] = float(filtered[0])
                self._x[4] = float(self._delta_act_est)
            if NX >= 2:
                px, py = float(self._x[0]), float(self._x[1])
                if not self._trail_pts or math.hypot(px - self._trail_pts[-1][0], py - self._trail_pts[-1][1]) >= 0.03:
                    self._trail_pts.append((px, py))
                    if len(self._trail_pts) > 600:
                        self._trail_pts = self._trail_pts[-600:]

        def _on_px4(self, msg):
            # PX4 stamps microseconds on the system clock. Receipt time on the
            # node clock stays consistent when use_sim_time is on.
            now_s = self._clock_s()
            position = list(msg.position)
            velocity = list(msg.velocity)
            if not self._watchdog.on_odom(now_s, position[:3], velocity[:3]):
                self._warn_stale(now_s, "rejected invalid or spiked PX4 odometry sample")
                return
            self._odom_seen = now_s
            self._fill_navigation(position[0], position[1], position[2], velocity[0], velocity[1], velocity[2])

        def _on_path(self, msg):
            if not msg.poses:
                return
            self._x_ref = self._goal_reference(msg.poses[-1].pose)

        def _on_scenario_name(self, msg):
            label = str(getattr(msg, "data", "") or "").strip()
            if label:
                self._scenario_name = label

        def _on_planned(self, msg):
            self._path_poses = list(msg.poses)

        def _on_plan_ok(self, msg):
            self._plan_ok = bool(msg.data)
            if not self._plan_ok:
                self._last_prediction = None
                self._publish_horizon(None)
                self._publish_visuals()

        def _on_corridors(self, msg):
            if not SAFE_CORRIDORS:
                return
            flat = np.asarray(list(msg.data), dtype=float)
            a_count = N_SAFE * SAFE_DIM * (horizon + 1)
            b_count = N_SAFE * (horizon + 1)
            if flat.size < a_count + b_count or not np.all(np.isfinite(flat[: a_count + b_count])):
                return
            self._controller._safe_A = flat[:a_count].reshape((N_SAFE * SAFE_DIM, horizon + 1), order="F")
            self._controller._safe_b = flat[a_count:a_count + b_count].reshape((N_SAFE, horizon + 1), order="F")

        def _reset_estimators(self):
            self._controller.reset_delay()
            self._offset.reset()
            self._bias[:] = 0.0
            self._x_prev = None
            self._u_applied = None
            self._last_timer_s = None

        def _goal_into_odom(self, msg):
            from autotunempc_sample.planner_runtime import apply_planar, try_lookup_planar

            px = float(msg.pose.position.x)
            py = float(msg.pose.position.y)
            pz = float(msg.pose.position.z)
            goal_yaw = _yaw_from_quaternion(msg.pose.orientation)
            if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(pz) and math.isfinite(goal_yaw)):
                self.get_logger().warning("mpc_node rejected non-finite /goal_pose", throttle_duration_sec=1.0)
                return False, None
            target = str(self.get_parameter("odom_frame").value) or "odom"
            source = str(getattr(getattr(msg, "header", None), "frame_id", "") or "").strip()
            if not source or source == target:
                return True, msg.pose
            delta = try_lookup_planar(
                self._tf_buffer,
                target,
                source,
                self.get_clock().now(),
                float(self.get_parameter("transform_tolerance").value),
            )
            if delta is None:
                self.get_logger().warning(
                    "TF %s -> %s unavailable in mpc_node; rejecting /goal_pose" % (source, target),
                    throttle_duration_sec=1.0,
                )
                return False, None
            mx, my, myaw = apply_planar(px, py, goal_yaw, delta)
            pose_copy = PoseStamped().pose
            pose_copy.position.x = mx
            pose_copy.position.y = my
            pose_copy.position.z = pz
            pose_copy.orientation.x = 0.0
            pose_copy.orientation.y = 0.0
            pose_copy.orientation.z = float(math.sin(0.5 * myaw))
            pose_copy.orientation.w = float(math.cos(0.5 * myaw))
            return True, pose_copy

        def _on_goal(self, msg):
            ok, pose_odom = self._goal_into_odom(msg)
            if not ok or pose_odom is None:
                return
            self._x_ref = self._goal_reference(pose_odom)
            self._path_poses = []
            self._goal_latched = False
            self._last_prediction = None
            self._trail_pts = [(float(self._x[0]), float(self._x[1]))] if NX >= 2 else []
            self._publish_horizon(None)
            self._publish_visuals()

        def _terminal_reference(self):
            if not self._path_poses:
                return unwrap_reference(self._x, self._x_ref)
            end_ref = self._goal_reference(self._path_poses[-1].pose)
            width = 3 if (HOVER_SAFE and NX >= 3) else min(2, NX)
            if float(np.linalg.norm(self._x_ref[:width] - end_ref[:width])) <= 0.6:
                return unwrap_reference(self._x, self._x_ref)
            return end_ref

        def _terminal_blended_yaw(self, state0, terminal):
            """Smoothly blend heading from goal bearing to goal_yaw near the goal."""

            if (
                PLANT_ID not in ("unicycle_kinematics", "icr_skid_steer")
                or int(HEADING_INDEX) < 0
                or NX < 3
                or NU < 2
                or float(np.asarray(u_min, dtype=float).reshape(NU)[0]) < -1.0e-6
            ):
                return None
            dx_g = float(terminal[0] - state0[0])
            dy_g = float(terminal[1] - state0[1])
            pos_err = math.hypot(dx_g, dy_g)
            pos_gate = max(0.03, float(self._goal_pos_tol))
            if pos_err <= pos_gate:
                return None
            h_idx = int(HEADING_INDEX)
            cur_yaw = float(state0[h_idx])
            bearing = math.atan2(dy_g, dx_g)
            b_err = (bearing - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi
            # Avoid backward pirouette if already within ~4.5 cm of the goal mark.
            if abs(b_err) > 1.35 and pos_err < 0.045:
                return None
            return cur_yaw + b_err, b_err, pos_err

        def _reference_along_plan(self):
            if not self._path_poses:
                return unwrap_reference(self._x, self._x_ref)
            best = 0
            best_distance = 1.0e18
            for index, pose in enumerate(self._path_poses):
                dx = float(pose.pose.position.x) - float(self._x[0])
                dy = float(pose.pose.position.y) - float(self._x[1] if NX > 1 else 0.0)
                distance = dx * dx + dy * dy
                if distance <= best_distance + 1.0e-6:
                    best = index
                    best_distance = distance
            ahead = min(len(self._path_poses) - 1, best + max(1, int(horizon) // 3))
            terminal = np.array(self._terminal_reference(), dtype=float, copy=True)
            ahead_pose = self._path_poses[ahead].pose
            ahead_to_goal = (
                math.hypot(
                    float(ahead_pose.position.x) - float(terminal[0]),
                    float(ahead_pose.position.y) - float(terminal[1]),
                )
                if NX >= 2
                else 0.0
            )
            if ahead >= len(self._path_poses) - 1 or ahead_to_goal <= 0.10:
                if (
                    PLANT_ID in ("unicycle_kinematics", "icr_skid_steer")
                    and int(HEADING_INDEX) >= 0
                    and NX >= 3
                    and NU >= 2
                    and float(np.asarray(u_min, dtype=float).reshape(NU)[0]) >= -1.0e-6
                ):
                    dx_g = float(terminal[0] - self._x[0])
                    dy_g = float(terminal[1] - self._x[1])
                    pos_err = math.hypot(dx_g, dy_g)
                    pos_gate = max(0.055, float(self._goal_pos_tol) * 1.4)
                    if pos_err > pos_gate:
                        h_idx = int(HEADING_INDEX)
                        cur_yaw = float(self._x[h_idx])
                        bearing = math.atan2(dy_g, dx_g)
                        b_err = (bearing - cur_yaw + math.pi) % (2.0 * math.pi) - math.pi
                        if abs(b_err) <= 0.95 or pos_err >= 0.10:
                            terminal[h_idx] = cur_yaw + b_err
                            if pos_err < 0.15:
                                align_xy = max(0.0, min(1.0, (0.35 - abs(b_err)) / 0.25))
                                terminal[0] = float(self._x[0]) + 0.70 * align_xy * dx_g
                                terminal[1] = float(self._x[1]) + 0.70 * align_xy * dy_g
                            elif pos_err < 0.35:
                                align_xy = max(0.0, min(1.0, (0.55 - abs(b_err)) / 0.35))
                                terminal[0] = float(self._x[0]) + align_xy * dx_g
                                terminal[1] = float(self._x[1]) + align_xy * dy_g
                return terminal
            return self._goal_reference(ahead_pose)

        def _build_horizon_window(self, state0):
            if len(self._path_poses) < 2:
                return None
            n_poses = len(self._path_poses)
            best = 0
            best_distance = 1.0e18
            for index, pose in enumerate(self._path_poses):
                dx = float(pose.pose.position.x) - float(state0[0])
                dy = float(pose.pose.position.y) - float(state0[1] if NX > 1 else 0.0)
                distance = dx * dx + dy * dy
                if distance <= best_distance + 1.0e-6:
                    best = index
                    best_distance = distance
            terminal = self._terminal_reference()
            state_rows = np.zeros((horizon + 1, NX), dtype=float)
            prev_yaw = float(state0[HEADING_INDEX]) if int(HEADING_INDEX) >= 0 else 0.0
            for knot in range(horizon + 1):
                idx = min(n_poses - 1, best + knot)
                if idx >= n_poses - 1:
                    row = np.array(terminal, dtype=float, copy=True)
                else:
                    row = np.array(self._goal_reference(self._path_poses[idx].pose), dtype=float, copy=True)
                if int(HEADING_INDEX) >= 0:
                    h_idx = int(HEADING_INDEX)
                    delta = (float(row[h_idx]) - prev_yaw + math.pi) % (2.0 * math.pi) - math.pi
                    row[h_idx] = prev_yaw + delta
                    prev_yaw = float(row[h_idx])
                state_rows[knot] = row
            input_rows = np.zeros((horizon, NU), dtype=float)
            if HOVER_SAFE:
                hover_u = np.array(HOVER_COMMAND, dtype=float).reshape(NU)
                input_rows[:] = hover_u
            elif NX >= 2 and NU >= 1:
                low = np.asarray(u_min, dtype=float).reshape(NU)
                high = np.asarray(u_max, dtype=float).reshape(NU)
                dt_val = max(float(dt), 1.0e-3)
                for knot in range(horizon):
                    dx = float(state_rows[knot + 1, 0] - state_rows[knot, 0])
                    dy = float(state_rows[knot + 1, 1] - state_rows[knot, 1])
                    speed = math.hypot(dx, dy) / dt_val
                    if int(HEADING_INDEX) >= 0:
                        h_idx = int(HEADING_INDEX)
                        yaw = float(state_rows[knot, h_idx])
                        if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.0:
                            speed = -speed
                        yaw_rate = float(state_rows[knot + 1, h_idx] - state_rows[knot, h_idx]) / dt_val
                    else:
                        yaw_rate = 0.0
                    cmd = np.zeros(NU, dtype=float)
                    cmd[0] = speed
                    if NU > 1:
                        if PLANT_ID == "ackermann":
                            if abs(speed) >= 0.05:
                                wb = float(globals().get("WHEELBASE", 0.3) or 0.3)
                                kus = max(0.0, float(globals().get("UNDERSTEER_GRADIENT", 0.0) or 0.0))
                                cmd[1] = math.atan(wb * (1.0 + kus * speed * speed) * yaw_rate / speed)
                            else:
                                cmd[1] = 0.0
                        else:
                            cmd[1] = yaw_rate
                    input_rows[knot] = np.clip(cmd, low, high)
                    if PLANT_ID == "ackermann" and NX == 5 and NU >= 2:
                        state_rows[knot, 3] = float(input_rows[knot, 0])
                        state_rows[knot, 4] = float(input_rows[knot, 1])
                if PLANT_ID == "ackermann" and NX == 5:
                    if horizon > 0 and NU >= 2 and (best + horizon < n_poses - 1):
                        state_rows[horizon, 3] = float(input_rows[horizon - 1, 0])
                        state_rows[horizon, 4] = float(input_rows[horizon - 1, 1])
                    else:
                        state_rows[horizon, 3] = 0.0
                        state_rows[horizon, 4] = 0.0
            # Pure bearing alignment during final XY closure, then clean in-place yaw finish.
            end_gap = (
                math.hypot(float(state_rows[-1, 0] - terminal[0]), float(state_rows[-1, 1] - terminal[1]))
                if NX >= 2
                else 0.0
            )
            cur_gap = (
                math.hypot(float(state0[0] - terminal[0]), float(state0[1] - terminal[1]))
                if NX >= 2
                else 0.0
            )
            if best >= max(0, n_poses - 4) or (end_gap <= 0.06 and cur_gap <= 0.22):
                blended = self._terminal_blended_yaw(state0, terminal)
                if blended is not None:
                    target_yaw, b_err, pos_err = blended
                    h_idx = int(HEADING_INDEX)
                    low = np.asarray(u_min, dtype=float).reshape(NU)
                    high = np.asarray(u_max, dtype=float).reshape(NU)
                    align_xy = max(0.0, min(1.0, (0.70 - abs(b_err)) / 0.40)) if pos_err < 0.35 else 1.0
                    tx = float(state0[0]) + align_xy * float(terminal[0] - state0[0])
                    ty = float(state0[1]) + align_xy * float(terminal[1] - state0[1])
                    state_rows[:, 0] = tx
                    state_rows[:, 1] = ty
                    state_rows[:, h_idx] = target_yaw
                    v_ff = min(0.55, pos_err / max(float(dt) * 3.5, 0.15)) * align_xy
                    w_ff = float(np.clip(2.0 * b_err, low[1], high[1]))
                    input_rows[:, 0] = float(np.clip(v_ff, low[0], high[0]))
                    input_rows[:, 1] = w_ff
            elif end_gap <= 0.08 and 0.18 < cur_gap <= 0.70:
                # Smooth mid-approach bearing bias so curved arrivals hit center without a 3-point terminal wiggle.
                blended = self._terminal_blended_yaw(state0, terminal)
                if blended is not None:
                    target_yaw, b_err, _pos_err = blended
                    if abs(b_err) < 0.70:
                        h_idx = int(HEADING_INDEX)
                        for knot in range(horizon + 1):
                            w_bias = 0.45 * (1.0 - knot / float(max(horizon, 1)))
                            d_yaw = (target_yaw - float(state_rows[knot, h_idx]) + math.pi) % (2.0 * math.pi) - math.pi
                            state_rows[knot, h_idx] = float(state_rows[knot, h_idx]) + w_bias * d_yaw
            return state_rows, input_rows

        def _publish_horizon(self, prediction):
            if self._horizon_pub is None:
                return
            message = Path()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = str(self.get_parameter("odom_frame").value) or "odom"
            if prediction is not None:
                for row in np.asarray(prediction, dtype=float):
                    pose = PoseStamped()
                    pose.header = message.header
                    if NX >= 1:
                        pose.pose.position.x = float(row[0])
                    if NX >= 2:
                        pose.pose.position.y = float(row[1])
                    if HOVER_SAFE and NX >= 3:
                        pose.pose.position.z = float(row[2])
                    pose.pose.orientation.w = 1.0
                    message.poses.append(pose)
            self._horizon_pub.publish(message)

        def _publish_visuals(self):
            if self._visuals_pub is None or _Marker is None or _MarkerArray is None or _Point is None:
                return
            array = _MarkerArray()
            stamp = self.get_clock().now().to_msg()
            frame = str(self.get_parameter("odom_frame").value) or "odom"
            base_frame = str(self.get_parameter("base_frame").value) or "base_link"

            def _del(ns, mid=0, f_id=None):
                m = _Marker()
                m.header.frame_id = f_id or frame
                m.header.stamp = stamp
                m.ns = ns
                m.id = int(mid)
                m.action = _Marker.DELETE
                return m

            # 1. Actual driven robot trail (in-place update, cleared cleanly per goal).
            if len(self._trail_pts) >= 2:
                trail = _Marker()
                trail.header.frame_id = frame
                trail.header.stamp = stamp
                trail.ns = "driven_trail"
                trail.id = 0
                trail.type = _Marker.LINE_STRIP
                trail.action = _Marker.ADD
                trail.pose.orientation.w = 1.0
                trail.scale.x = 0.052
                trail.color.r = 1.0
                trail.color.g = 0.78
                trail.color.b = 0.14
                trail.color.a = 0.95
                for px, py in self._trail_pts:
                    pt = _Point()
                    pt.x = float(px)
                    pt.y = float(py)
                    pt.z = 0.036
                    trail.points.append(pt)
                array.markers.append(trail)
            else:
                array.markers.append(_del("driven_trail"))
            # 2. Trimmed remaining planned path (robot pose -> remaining knots).
            planned_added = False
            if self._plan_ok and len(self._path_poses) >= 2 and NX >= 2:
                best = 0
                best_d = 1.0e18
                for idx, pose in enumerate(self._path_poses):
                    dx = float(pose.pose.position.x) - float(self._x[0])
                    dy = float(pose.pose.position.y) - float(self._x[1])
                    d2 = dx * dx + dy * dy
                    if d2 <= best_d + 1.0e-6:
                        best = idx
                        best_d = d2
                rem = self._path_poses[best:]
                if len(rem) >= 1:
                    planned = _Marker()
                    planned.header.frame_id = frame
                    planned.header.stamp = stamp
                    planned.ns = "planned_path"
                    planned.id = 0
                    planned.type = _Marker.LINE_STRIP
                    planned.action = _Marker.ADD
                    planned.pose.orientation.w = 1.0
                    planned.scale.x = 0.036
                    planned.color.r = 0.22
                    planned.color.g = 0.96
                    planned.color.b = 0.48
                    planned.color.a = 0.78
                    p_cur = _Point()
                    p_cur.x = float(self._x[0])
                    p_cur.y = float(self._x[1])
                    p_cur.z = 0.048
                    planned.points.append(p_cur)
                    for pose in rem:
                        pt = _Point()
                        pt.x = float(pose.pose.position.x)
                        pt.y = float(pose.pose.position.y)
                        pt.z = 0.048
                        planned.points.append(pt)
                    array.markers.append(planned)
                    planned_added = True
            if not planned_added:
                array.markers.append(_del("planned_path"))
            # 3. Bold receding MPC predicted horizon + terminal tip dot.
            if self._plan_ok and not self._goal_latched and self._last_prediction is not None and len(self._last_prediction) >= 2 and NX >= 2:
                pred = np.asarray(self._last_prediction, dtype=float)
                hor = _Marker()
                hor.header.frame_id = frame
                hor.header.stamp = stamp
                hor.ns = "mpc_horizon"
                hor.id = 0
                hor.type = _Marker.LINE_STRIP
                hor.action = _Marker.ADD
                hor.pose.orientation.w = 1.0
                hor.scale.x = 0.075
                hor.color.r = 0.0
                hor.color.g = 0.90
                hor.color.b = 1.0
                hor.color.a = 1.0
                for row in pred:
                    pt = _Point()
                    pt.x = float(row[0])
                    pt.y = float(row[1])
                    pt.z = float(row[2]) if (HOVER_SAFE and NX >= 3) else 0.068
                    hor.points.append(pt)
                array.markers.append(hor)
                tip = _Marker()
                tip.header.frame_id = frame
                tip.header.stamp = stamp
                tip.ns = "mpc_horizon_tip"
                tip.id = 0
                tip.type = _Marker.SPHERE
                tip.action = _Marker.ADD
                tip.pose.position.x = float(pred[-1, 0])
                tip.pose.position.y = float(pred[-1, 1])
                tip.pose.position.z = float(pred[-1, 2]) if (HOVER_SAFE and NX >= 3) else 0.075
                tip.pose.orientation.w = 1.0
                tip.scale.x = 0.12
                tip.scale.y = 0.12
                tip.scale.z = 0.12
                tip.color.r = 0.0
                tip.color.g = 0.94
                tip.color.b = 1.0
                tip.color.a = 1.0
                array.markers.append(tip)
            else:
                array.markers.append(_del("mpc_horizon"))
                array.markers.append(_del("mpc_horizon_tip"))
            # 4. Active goal target ring.
            terminal = self._terminal_reference()
            if NX >= 2:
                ring = _Marker()
                ring.header.frame_id = frame
                ring.header.stamp = stamp
                ring.ns = "goal_ring"
                ring.id = 0
                ring.type = _Marker.LINE_STRIP
                ring.action = _Marker.ADD
                ring.pose.orientation.w = 1.0
                ring.scale.x = 0.030
                if not self._plan_ok:
                    ring.color.r, ring.color.g, ring.color.b, ring.color.a = 1.0, 0.25, 0.25, 0.90
                elif self._goal_latched:
                    ring.color.r, ring.color.g, ring.color.b, ring.color.a = 0.25, 1.0, 0.58, 0.90
                else:
                    ring.color.r, ring.color.g, ring.color.b, ring.color.a = 1.0, 0.25, 0.85, 0.88
                gx, gy = float(terminal[0]), float(terminal[1])
                for k in range(29):
                    ang = 2.0 * math.pi * (k / 28.0)
                    pt = _Point()
                    pt.x = gx + 0.14 * math.cos(ang)
                    pt.y = gy + 0.14 * math.sin(ang)
                    pt.z = 0.032
                    ring.points.append(pt)
                array.markers.append(ring)
            # 5. Compact 3D HUD anchored in base_link frame (transforms smoothly at 60 FPS via TF).
            backend = str(self.get_parameter("solver_backend").value or "ipopt").strip().lower()
            solver_label = "SQP-RTI" if backend == "sqp_rti" else ("FATROP" if backend == "fatrop" else "IPOPT")
            ms = float(self._solve_ms_ema) if self._solve_ms_ema is not None else float(self._last_solve_s) * 1.0e3
            hz = (1000.0 / ms) if ms > 0.05 else 0.0
            v_cmd = float(self._u_prev[0]) if NU >= 1 else 0.0
            w_cmd = float(self._u_prev[1]) if NU >= 2 else 0.0
            bias = np.asarray(self._last_bias, dtype=float).reshape(-1)
            d_norm = float(np.linalg.norm(bias[: min(3, bias.size)]))
            d_xy = bias[: min(3, bias.size)]
            d_str = ",".join(f"{val:+.3f}" for val in d_xy)
            d_tag = " [COMPENSATING]" if (d_norm >= 0.012 and not self._goal_latched and self._plan_ok) else ""
            pos_err = math.hypot(float(terminal[0] - self._x[0]), float(terminal[1] - self._x[1])) if NX >= 2 else 0.0
            if not self._plan_ok:
                status_line = "BLOCKED GOAL - SAFE STOP"
            elif self._health_state in (HEALTH_ODOM_TIMEOUT, HEALTH_ESTOP, HEALTH_SHIFTED_FALLBACK):
                status_line = f"{self._health_state} ({self._health_reason})" if self._health_reason else self._health_state
            elif self._goal_latched:
                status_line = f"GOAL REACHED (err {pos_err:.3f}m)"
            else:
                status_line = f"TRACKING (err {pos_err:.2f}m)"
            hud = _Marker()
            hud.header.frame_id = base_frame
            hud.header.stamp.sec = 0
            hud.header.stamp.nanosec = 0
            hud.frame_locked = True
            hud.ns = "hud"
            hud.id = 0
            hud.type = _Marker.TEXT_VIEW_FACING
            hud.action = _Marker.ADD
            hud.pose.position.x = 0.0
            hud.pose.position.y = 0.0
            hud.pose.position.z = 1.25
            hud.pose.orientation.w = 1.0
            hud.scale.z = 0.13
            if not self._plan_ok:
                hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.38, 0.38, 1.0
            elif self._goal_latched:
                hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.35, 1.0, 0.65, 1.0
            elif d_norm >= 0.012:
                hud.color.r, hud.color.g, hud.color.b, hud.color.a = 1.0, 0.86, 0.36, 1.0
            else:
                hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.94, 0.97, 1.0, 1.0
            hud.text = (
                f"{self._scenario_name}\n"
                f"{solver_label} {ms:.1f}ms ({hz:.0f}Hz) | v:{v_cmd:+.2f} w:{w_cmd:+.2f}\n"
                f"d_hat:[{d_str}] |d|={d_norm:.3f}{d_tag}\n"
                f"{status_line}"
            )
            array.markers.append(hud)
            self._visuals_pub.publish(array)

        def _goal_reference(self, pose):
            if HOVER_SAFE and NX >= 3:
                reference = np.array(self._x_ref, copy=True)
                reference[0] = float(pose.position.x)
                reference[1] = float(pose.position.y)
                reference[2] = float(pose.position.z)
                return reference
            return _pose_into(self._x, self._x_ref, pose)

        def _world_accel(self, command):
            roll = float(command[0])
            pitch = float(command[1])
            thrust = float(command[2])
            vx = float(self._x[3]) if NX >= 6 else 0.0
            vy = float(self._x[4]) if NX >= 6 else 0.0
            vz = float(self._x[5]) if NX >= 6 else 0.0
            ax = QUAD_GRAVITY * math.tan(pitch) - QUAD_DRAG * vx
            ay = -QUAD_GRAVITY * math.tan(roll) - QUAD_DRAG * vy
            az = thrust - QUAD_GRAVITY - QUAD_DRAG * vz
            return ax, ay, az

        def _publish(self, command):
            command = finite_command(command, np.array(HOVER_COMMAND, dtype=float) if HOVER_SAFE else np.zeros(NU))
            command = np.clip(command, self._u_min_live, self._u_max_live)
            command = apply_safety_hook(command, self._x)
            if HOVER_SAFE and NU >= 3:
                from geometry_msgs.msg import AccelStamped
                ax, ay, az = self._world_accel(command)
                stamped = AccelStamped()
                stamped.header.stamp = self.get_clock().now().to_msg()
                stamped.header.frame_id = self._frame_id
                stamped.accel.linear.x = ax
                stamped.accel.linear.y = ay
                stamped.accel.linear.z = az
                if self._accel is not None:
                    self._accel.publish(stamped)
                twist = Twist()
                twist.angular.x = float(command[0])
                twist.angular.y = float(command[1])
                twist.linear.z = float(command[2])
                self._cmd.publish(twist)
                self._publish_px4(float(command[0]), float(command[1]), float(command[2]))
                return
            if NU >= 2:
                self._last_delta_cmd = float(command[1])
            fields = velocity_message_fields(
                command, self._stamped, self._frame_id, self._ackermann_twist_mode
            )
            if self._stamped:
                message = self._stamp_type()
                message.header.stamp = self.get_clock().now().to_msg()
                message.header.frame_id = fields["frame_id"]
                message.twist.linear.x = fields["linear_x"]
                message.twist.angular.z = fields["angular_z"]
            else:
                message = Twist()
                message.linear.x = fields["linear_x"]
                message.angular.z = fields["angular_z"]
            message = apply_message_hook(command, message, self._stamped)
            self._cmd.publish(message)

        def _publish_px4(self, roll, pitch, thrust):
            if self._attitude is None or self._thrust_pub is None:
                return
            half_roll = 0.5 * roll
            half_pitch = 0.5 * pitch
            cr, sr = math.cos(half_roll), math.sin(half_roll)
            cp, sp = math.cos(half_pitch), math.sin(half_pitch)
            attitude = self._attitude_type()
            quaternion = [cr * cp, sr * cp, cr * sp, -sr * sp]
            if hasattr(attitude, "q_d"):
                attitude.q_d = quaternion
            self._attitude.publish(attitude)
            thrust_msg = self._thrust_type()
            if hasattr(thrust_msg, "xyz"):
                thrust_msg.xyz = [0.0, 0.0, float(thrust)]
            self._thrust_pub.publish(thrust_msg)

        def _publish_health(self, state, solve_ms=0.0, odom_age_s=None, reason=""):
            self._health_state = state
            self._health_reason = str(reason or "")
            p95_ms = float(np.percentile(self._solve_ms_window, 95)) if self._solve_ms_window else None
            wcet_ms = self._wcet_ms if self._solve_ms_window else None
            odom_age_ms = None if (odom_age_s is None or not math.isfinite(float(odom_age_s))) else float(odom_age_s) * 1.0e3
            backend = str(self.get_parameter("solver_backend").value or "ipopt")
            payload = format_health_payload(
                state=state,
                solve_ms=float(solve_ms),
                solve_ms_p95=p95_ms,
                wcet_ms=wcet_ms,
                budget_ms=float(self._period) * 1.0e3,
                fallback_count=int(self._fallback.total_fallbacks),
                consecutive_fallbacks=int(self._fallback.consecutive_fallbacks),
                odom_age_ms=odom_age_ms,
                goal_latched=bool(self._goal_latched),
                backend=backend,
                tick=int(self._ticks),
                reason=self._health_reason,
            )
            if self._health_pub is not None and _String is not None:
                msg = _String()
                msg.data = payload
                self._health_pub.publish(msg)
            if self._diag_pub is not None and _DiagArray is not None and _DiagStatus is not None and _KeyValue is not None:
                arr = _DiagArray()
                arr.header.stamp = self.get_clock().now().to_msg()
                st = _DiagStatus()
                st.name = "autotunempc/mpc_controller"
                st.hardware_id = str(PLANT_ID)
                st.message = f"{state}: {self._health_reason}" if self._health_reason else str(state)
                if state == HEALTH_OK:
                    st.level = _DiagStatus.OK
                elif state in (HEALTH_SHIFTED_FALLBACK, HEALTH_BLOCKED):
                    st.level = _DiagStatus.WARN
                else:
                    st.level = _DiagStatus.ERROR
                st.values = [
                    _KeyValue(key="state", value=str(state)),
                    _KeyValue(key="solve_ms", value=f"{float(solve_ms):.3f}"),
                    _KeyValue(key="wcet_ms", value=f"{float(self._wcet_ms):.3f}"),
                    _KeyValue(key="fallback_count", value=str(int(self._fallback.total_fallbacks))),
                ]
                arr.status.append(st)
                self._diag_pub.publish(arr)

        def _safe_stop(self):
            if HOVER_SAFE:
                return np.array(HOVER_COMMAND, dtype=float).reshape(NU)
            return np.zeros(NU)

        def _on_timer(self):
            now = self._clock_s()
            stop_command = self._safe_stop()
            du_lo = np.asarray(du_min, dtype=float).reshape(NU)
            du_hi = np.asarray(du_max, dtype=float).reshape(NU)
            if not self._plan_ok:
                command = _slew_toward(
                    self._u_prev,
                    stop_command,
                    self._u_min_live,
                    self._u_max_live,
                    du_lo,
                    du_hi,
                )
                self._controller.reset_delay()
                self._fallback.clear_horizon()
                self._fallback_count = 0
                self._publish(command)
                self._u_prev = finite_command(command, stop_command)
                measured = np.array(self._x, copy=True)
                if self._offset.active:
                    self._offset.push(measured, self._u_prev, self._u_prev)
                self._x_prev = measured
                self._u_applied = np.array(self._u_prev, copy=True)
                self._last_timer_s = now
                self._last_bias[:] = 0.0
                self._last_prediction = None
                self._publish_horizon(None)
                age_s = None if self._watchdog.last_valid_s is None else max(0.0, now - self._watchdog.last_valid_s)
                self._publish_health(HEALTH_BLOCKED, solve_ms=0.0, odom_age_s=age_s, reason="plan_blocked")
                self._publish_visuals()
                self.get_logger().warning("blocked goal; ramping to safe stop on /cmd_vel", throttle_duration_sec=1.0)
                return
            if self._watchdog.consume_relocalized():
                self._reset_estimators()
                if self._rt not in (None, False):
                    self._rt.reset_warm_start()
            odom_ok, guarded, odom_age_s = self._watchdog.evaluate(
                now,
                self._u_prev,
                stop_command,
                self._u_min_live,
                self._u_max_live,
                du_lo,
                du_hi,
            )
            if (not odom_ok) or self._odom_seen is None:
                self._controller.reset_delay()
                self._fallback.clear_horizon()
                self._offset.reset()
                self._bias[:] = 0.0
                self._x_prev = None
                self._u_applied = None
                self._last_timer_s = None
                self._u_prev = finite_command(guarded, stop_command)
                self._publish(self._u_prev)
                reason = "sensor_degraded" if self._watchdog.degraded else "odom_stale"
                self._publish_health(HEALTH_ODOM_TIMEOUT, solve_ms=0.0, odom_age_s=odom_age_s, reason=reason)
                self._publish_visuals()
                self._warn_stale(now, "stale or degraded /odom; ramping to safe stop on /cmd_vel")
                return
            measured = np.array(self._x, copy=True)
            elapsed_s = None if self._last_timer_s is None else max(0.0, now - self._last_timer_s)
            if self._offset.active:
                predicted, previous, bias = self._offset.correct(measured, elapsed_s=elapsed_s)
                if int(self._offset.delay_steps) == 0:
                    previous = self._u_prev
                solve_state = predicted
                solve_prev = previous
                solve_bias = bias if self._offset.observe else None
            else:
                if ENABLE_DISTURBANCE_OBSERVER and self._x_prev is not None:
                    self._bias = _observe(self._bias, self._x, _nominal_step(self._controller._flow, self._x_prev, self._u_applied))
                solve_state = self._x
                solve_prev = self._u_prev
                solve_bias = self._bias if ENABLE_DISTURBANCE_OBSERVER else None
            self._last_bias = np.zeros(NX) if solve_bias is None else np.asarray(solve_bias, dtype=float).reshape(NX)
            self._controller._preview_step = int(self._ticks)
            reference = self._reference_along_plan()
            if not self._controller._delay:
                from autotunempc_sample.field_guards import predict_solve_state
                solve_state = predict_solve_state(
                    solve_state,
                    solve_prev,
                    float(self._last_solve_s) + float(self._transport_delay_s),
                    float(dt),
                    lambda held_state, held_command: _nominal_step(self._controller._flow, held_state, held_command),
                    int(HEADING_INDEX),
                )
            from autotunempc_sample.field_guards import goal_latch
            latched, held = goal_latch(
                measured,
                self._terminal_reference(),
                self._goal_latched,
                self._goal_pos_tol,
                self._goal_yaw_tol,
                self._goal_reengage,
                stop_command,
                -1 if HOVER_SAFE else int(HEADING_INDEX),
                3 if HOVER_SAFE else min(2, int(NX)),
            )
            if latched:
                self._goal_latched = True
                command = np.asarray(held, dtype=float).reshape(NU)
                command = np.clip(command, self._u_prev + du_lo, self._u_prev + du_hi)
                self._u_prev = finite_command(command, command)
                if self._offset.active:
                    self._offset.push(measured, self._u_prev, self._u_prev)
                self._x_prev = np.array(self._x, copy=True)
                self._u_applied = np.array(self._u_prev, copy=True)
                self._last_timer_s = now
                self._publish(self._u_prev)
                self._last_prediction = None
                self._publish_horizon(None)
                self._publish_health(HEALTH_OK, solve_ms=0.0, odom_age_s=odom_age_s, reason="goal_latched")
                self._publish_visuals()
                self._ticks += 1
                return
            self._goal_latched = False
            backend = str(self.get_parameter("solver_backend").value)
            self._controller._plan_window = self._build_horizon_window(solve_state)
            if backend in ("sqp_rti", "fatrop") or _as_bool(self.get_parameter("codegen").value):
                command, info = self._rt_step(reference, backend, solve_state, solve_prev, solve_bias)
            else:
                command, info = safe_command(self._controller, solve_state, reference, solve_prev, solve_bias)
            # A solve longer than the remaining odom budget must still ramp to safe stop.
            now_after = self._clock_s()
            odom_ok_after, guarded_after, odom_age_after = self._watchdog.evaluate(
                now_after,
                self._u_prev,
                stop_command,
                self._u_min_live,
                self._u_max_live,
                du_lo,
                du_hi,
            )
            if not odom_ok_after:
                self._controller.reset_delay()
                self._fallback.clear_horizon()
                self._bias[:] = 0.0
                self._x_prev = None
                self._u_applied = None
                self._offset.reset()
                self._last_timer_s = None
                self._u_prev = finite_command(guarded_after, stop_command)
                self._publish(self._u_prev)
                self._publish_health(
                    HEALTH_ODOM_TIMEOUT,
                    solve_ms=float(info.get("solve_time_s") or 0.0) * 1.0e3,
                    odom_age_s=odom_age_after,
                    reason="odom_stale_post_solve",
                )
                self._publish_visuals()
                self._warn_stale(now_after, "stale /odom after the solve; ramping to safe stop on /cmd_vel")
                return
            self._last_solve_s = float(info.get("solve_time_s") or 0.0)
            solve_ms = self._last_solve_s * 1.0e3
            if solve_ms > 0.0 and math.isfinite(solve_ms):
                self._solve_ms_ema = solve_ms if self._solve_ms_ema is None else (0.75 * self._solve_ms_ema + 0.25 * solve_ms)
                self._solve_ms_window.append(solve_ms)
                if len(self._solve_ms_window) > 64:
                    self._solve_ms_window = self._solve_ms_window[-64:]
                if solve_ms > self._wcet_ms:
                    self._wcet_ms = solve_ms
            overrun_limit_s = self._solve_overrun_s if self._solve_overrun_s > 0.0 else max(1.5 * self._period, float(dt))
            overrun = self._last_solve_s > overrun_limit_s
            valid_solve = bool(info.get("success")) and np.all(np.isfinite(command)) and not overrun
            if valid_solve:
                u_horizon = info.get("control_horizon")
                self._fallback.update_valid(command if u_horizon is None else u_horizon)
                self._fallback_count = 0
                health_state = HEALTH_OK
                health_reason = ""
                stopped = False
            else:
                reason = "solver_overrun" if overrun else str(info.get("fallback") or info.get("status") or "infeasible")
                command, health_state, stopped = self._fallback.step_fallback(
                    self._u_prev,
                    stop_command,
                    self._u_min_live,
                    self._u_max_live,
                    du_lo,
                    du_hi,
                    self._max_fallback,
                    reason=reason,
                )
                self._fallback_count = self._fallback.consecutive_fallbacks
                health_reason = reason
            self._u_prev = finite_command(command, stop_command)
            if self._offset.active:
                if self._offset.delay.commands:
                    applied = np.array(self._offset.delay.commands[0], dtype=float, copy=True)
                else:
                    applied = np.array(self._u_prev, dtype=float, copy=True)
                self._offset.push(measured, applied, self._u_prev)
            self._x_prev = np.array(self._x, copy=True)
            self._u_applied = np.array(self._u_prev, copy=True)
            self._last_timer_s = now
            self._ticks += 1
            self._publish(self._u_prev)
            self._last_prediction = info.get("prediction") if valid_solve else None
            self._publish_horizon(self._last_prediction)
            self._publish_health(health_state, solve_ms=solve_ms, odom_age_s=odom_age_after, reason=health_reason)
            self._publish_visuals()
            if stopped:
                self._controller.reset_delay()
                self._bias[:] = 0.0
                self._x_prev = None
                self._u_applied = None
                self.get_logger().error(
                    "Solver fallback exceeded %s steps (%s); ramping to safe stop on /cmd_vel"
                    % (self._max_fallback, health_reason)
                )
            elif not valid_solve:
                self.get_logger().warning(
                    "Shifted-horizon fallback %s/%s (%s): stepping valid tail toward safe stop"
                    % (self._fallback_count, self._max_fallback, health_reason)
                )

        def destroy_node(self):
            try:
                self._publish(self._safe_stop())
            except Exception:
                pass
            return super().destroy_node()

    rclpy.init()
    node = MpcNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
