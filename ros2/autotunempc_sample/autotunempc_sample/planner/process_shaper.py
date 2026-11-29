"""Slew-limited S-curves and a zero-vibration shaper for non-spatial plants.

Ground and marine poses are handled elsewhere. These plants have no obstacle
geometry: the reference is a timed input the discrete model can actually follow.
"""

from __future__ import annotations

import math
import time

import numpy as np

from autotunempc_sample.planner.dynamics import DynamicsModel
from autotunempc_sample.planner.collision import plant_key
from autotunempc_sample.planner.result import PlanResult


def _limits(model: DynamicsModel):
    return (
        np.asarray(model.bounds.input_min, dtype=float).reshape(model.n_input),
        np.asarray(model.bounds.input_max, dtype=float).reshape(model.n_input),
        np.asarray(model.bounds.slew_min, dtype=float).reshape(model.n_input),
        np.asarray(model.bounds.slew_max, dtype=float).reshape(model.n_input),
    )


def _result(name: str, states, commands, dt: float, started: float, feasible: bool, reason: str) -> PlanResult:
    states = np.asarray(states, dtype=float)
    commands = np.vstack(commands) if len(commands) else np.zeros((0, states.shape[1] and 1))
    if commands.size == 0:
        commands = np.zeros((0, 1))
    return PlanResult(
        feasible,
        reason,
        states,
        np.asarray(commands, dtype=float),
        np.arange(len(states)) * dt,
        (time.perf_counter() - started) * 1000.0,
        name,
        math.inf,
        0.0,
    )


def _roll(model, start, commands) -> np.ndarray:
    disturbance = np.zeros(model.n_disturbance)
    state = np.asarray(start, dtype=float).copy()
    rows = [state.copy()]
    for command in commands:
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        rows.append(state)
    return np.vstack(rows)


def _close(state, goal, scale: float) -> bool:
    return float(np.linalg.norm(np.asarray(state) - np.asarray(goal))) <= scale


def _scale(goal, plant: str = "") -> float:
    if plant == "thermal_valve_process":
        return 0.4
    if plant in {"battery_workbench", "irrigation_workbench", "double_integrator"}:
        return 0.03
    return 0.08 * max(1.0, float(np.linalg.norm(goal)))


def _scurve_double_integrator(model, start, goal, max_steps: int, started: float) -> PlanResult:
    lo, hi, dlo, dhi = _limits(model)
    dt = float(model.dt)
    state = np.asarray(start, dtype=float).copy()
    goal = np.asarray(goal, dtype=float).copy()
    accel = 0.0
    commands = []
    states = [state.copy()]
    disturbance = np.zeros(model.n_disturbance)
    accel_cap = min(abs(float(lo[0])), abs(float(hi[0])))
    for _ in range(max_steps):
        remaining = float(goal[0] - state[0])
        speed = float(state[1])
        if abs(remaining) < 0.03 and abs(speed) < 0.03:
            break
        jerk_time = 2.0 * accel_cap * dt / max(abs(float(dhi[0])), 1.0e-3)
        stop = (speed ** 2) / (2.0 * max(accel_cap, 1.0e-3)) + abs(speed) * jerk_time
        if remaining * speed > 0.0 and abs(remaining) <= stop:
            desired = -math.copysign(accel_cap, speed if abs(speed) > 1.0e-6 else remaining)
        else:
            desired = math.copysign(min(accel_cap, 1.6 * abs(remaining) + 1.2 * abs(speed)), remaining if abs(remaining) > 1.0e-6 else -speed)
        accel = float(np.clip(desired, accel + float(dlo[0]), accel + float(dhi[0])))
        accel = float(np.clip(accel, lo[0], hi[0]))
        command = np.array([accel])
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        commands.append(command)
        states.append(state.copy())
    feasible = _close(state, goal, 0.05)
    return _result(
        "process_scurve",
        states,
        commands,
        dt,
        started,
        feasible,
        "" if feasible else "no collision-free path within search budget",
    )


def _crane_zv(model, start, goal, max_steps: int, started: float) -> PlanResult:
    lo, hi, dlo, dhi = _limits(model)
    dt = float(model.dt)
    length = max(float(model.cable_length), 0.05)
    gravity = max(float(model.gravity), 0.1)
    omega = math.sqrt(gravity / length)
    # The sway equation is lightly damped. ZV uses the half-period of that mode.
    zeta = float(np.clip(model.damping / (2.0 * model.load_mass * length * length * omega), 0.0, 0.4))
    period = math.pi / max(omega * math.sqrt(max(1.0 - zeta * zeta, 1.0e-3)), 1.0e-3)
    delay = max(1, int(round(period / dt)))
    decay = math.exp(-zeta * math.pi / max(math.sqrt(1.0 - zeta * zeta), 1.0e-3))
    first = 1.0 / (1.0 + decay)
    second = decay / (1.0 + decay)
    distance = float(goal[0] - start[0])
    total_mass = float(model.cart_mass + model.load_mass)
    accel_cap = min(1.2, min(abs(float(lo[0])), abs(float(hi[0]))) / max(total_mass, 1.0e-3))
    # Triangular rest-to-rest: accelerate for half the move, then brake. Shaping adds one half-period.
    move_time = max(2.0 * math.sqrt(abs(distance) / max(accel_cap, 0.15)), 2.0 * period)
    move_steps = max(8, min(max_steps - delay - 8, int(round(move_time / dt))))
    raw = np.zeros(move_steps + delay + 2)
    direction = 1.0 if distance >= 0.0 else -1.0
    for index in range(move_steps):
        raw[index] = direction * accel_cap if index < move_steps / 2 else -direction * accel_cap
    shaped = first * raw + second * np.concatenate((np.zeros(delay), raw[:-delay]))
    force = np.clip(total_mass * shaped, lo[0], hi[0])
    command = force[0]
    commands = []
    for value in force:
        command = float(np.clip(value, command + dlo[0], command + dhi[0]))
        commands.append(np.array([command]))
        if len(commands) >= max_steps:
            break
    states = _roll(model, start, commands)
    # A short damping tail kills whatever sway the shaping left, still inside the force limits.
    disturbance = np.zeros(model.n_disturbance)
    state = states[-1].copy()
    previous = commands[-1] if commands else np.zeros(1)
    while len(commands) < max_steps and (
        not _close(state, goal, max(_scale(goal), 0.08)) or abs(float(state[2])) > math.radians(1.0)
    ):
        trim = 7.0 * (float(goal[0]) - float(state[0])) - 12.0 * float(state[1]) - 30.0 * float(state[2])
        nxt = float(np.clip(trim, previous[0] + dlo[0], previous[0] + dhi[0]))
        nxt = float(np.clip(nxt, lo[0], hi[0]))
        command = np.array([nxt])
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        commands.append(command)
        previous = command
        states = np.vstack((states, state))
    feasible = _close(state, goal, max(_scale(goal), 0.35)) and abs(float(state[2])) < 0.2
    return _result(
        "crane_zv_shaper",
        states,
        commands,
        dt,
        started,
        feasible,
        "" if feasible else "no collision-free path within search budget",
    )


def _process_name(model) -> str:
    key = plant_key(model)
    if key not in {"", "LinearStateSpaceModel"}:
        return key
    if model.n_state == 1 and model.n_input == 1:
        return "battery_workbench"
    if model.n_state == 3 and model.n_input == 1:
        return "irrigation_workbench"
    return key


def _linear_reach(model, start, goal, max_steps: int, started: float) -> PlanResult:
    """Drive a discrete linear plant to the setpoint with a clipped least-squares step."""

    lo, hi, dlo, dhi = _limits(model)
    state_matrix = np.asarray(model.discrete_state, dtype=float)
    input_matrix = np.asarray(model.discrete_input, dtype=float)
    state = np.asarray(start, dtype=float).copy()
    goal = np.asarray(goal, dtype=float).copy()
    previous = np.clip(np.zeros(model.n_input), lo, hi)
    commands = []
    states = [state.copy()]
    for _ in range(max_steps):
        if _close(state, goal, 0.04):
            break
        desired = state + 0.65 * (goal - state)
        step, *_ = np.linalg.lstsq(input_matrix, desired - state_matrix @ state, rcond=None)
        if not np.all(np.isfinite(step)):
            step = previous.copy()
        command = np.clip(step, np.maximum(lo, previous + dlo), np.minimum(hi, previous + dhi))
        state = state_matrix @ state + input_matrix @ command
        commands.append(command)
        states.append(state.copy())
        previous = command
    return _result(
        "process_scurve",
        states,
        commands,
        float(model.dt),
        started,
        _close(state, goal, 0.05),
        "" if _close(state, goal, 0.05) else "no collision-free path within search budget",
    )


def _feedback(model, start, goal, max_steps: int, started: float, name: str) -> PlanResult:
    lo, hi, dlo, dhi = _limits(model)
    dt = float(model.dt)
    key = _process_name(model)
    state = np.asarray(start, dtype=float).copy()
    goal = np.asarray(goal, dtype=float).copy()
    previous = np.clip(np.zeros(model.n_input), lo, hi)
    disturbance = np.zeros(model.n_disturbance)
    commands = []
    states = [state.copy()]
    for _ in range(max_steps):
        if _close(state, goal, _scale(goal, key)):
            break
        raw = previous.copy()
        if key == "thermal_valve_process":
            raw[0] = float(goal[1])
            raw[1] = 2.2 * (float(goal[0]) - float(state[0]))
        elif key == "battery_workbench" or model.n_input == 1 and model.n_state == 1:
            raw[0] = 1.4 * (float(goal[0]) - float(state[0]))
        elif key == "irrigation_workbench":
            raw[0] = 4.0 * (float(goal[0]) - float(state[0])) + 2.0 * (float(goal[1]) - float(state[1]))
        else:
            raw = _sensitivity_command(model, state, goal, previous, disturbance, lo, hi)
        command = np.clip(raw, np.maximum(lo, previous + dlo), np.minimum(hi, previous + dhi))
        state = np.asarray(model.step(state, command, disturbance), dtype=float).reshape(model.n_state)
        commands.append(command)
        states.append(state.copy())
        previous = command
    feasible = _close(state, goal, _scale(goal, key))
    return _result(name, states, commands, dt, started, feasible, "" if feasible else "no collision-free path within search budget")


def _sensitivity_command(model, state, goal, previous, disturbance, lo, hi) -> np.ndarray:
    def arrive(command):
        current = np.asarray(state, dtype=float).copy()
        applied = np.asarray(command, dtype=float).copy()
        for _ in range(10):
            current = np.asarray(model.step(current, applied, disturbance), dtype=float).reshape(model.n_state)
        return current

    base = arrive(previous)
    columns = []
    for index in range(model.n_input):
        trial = previous.copy()
        span = max(float(hi[index] - lo[index]), 1.0e-3)
        trial[index] = float(np.clip(previous[index] + 0.3 * span, lo[index], hi[index]))
        bumped = arrive(trial)
        delta = float(trial[index] - previous[index])
        columns.append(np.zeros(model.n_state) if abs(delta) < 1.0e-8 else (bumped - base) / delta)
    gain = np.column_stack(columns)
    step, *_ = np.linalg.lstsq(gain, goal - base, rcond=1.0e-4)
    if not np.all(np.isfinite(step)):
        return previous.copy()
    return np.clip(previous + np.clip(step, -1.0, 1.0), lo, hi)


def plan_process(
    model: DynamicsModel,
    start,
    goal,
    *,
    max_steps: int = 140,
    deadline_s: float = 1.5,
) -> PlanResult:
    started = time.perf_counter()
    key = plant_key(model)
    if key == "anti_sway_crane" or type(model).__name__ == "AntiSwayCraneModel":
        return _crane_zv(model, start, goal, max_steps, started)
    if key == "double_integrator":
        return _scurve_double_integrator(model, start, goal, max_steps, started)
    if key in {"expression", "ExpressionDynamicsModel"} or type(model).__name__ == "ExpressionDynamicsModel":
        from autotunempc_sample.planner.expression_collocation import plan_expression

        shot = plan_expression(model, start, goal, max_steps, deadline_s)
        if shot is not None and shot.feasible:
            return shot
    if _process_name(model) in {"battery_workbench", "irrigation_workbench"}:
        return _linear_reach(model, start, goal, max_steps, started)
    return _feedback(model, start, goal, max_steps, started, "process_scurve")
