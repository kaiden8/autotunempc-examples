"""Coarse direct multiple-shooting for a caller-defined expression plant.

The transcription is a single IPOPT shot on the plant's own discrete map.
Inputs and input increments stay inside their bounds, so a successful shot
replays through ``model.step``. A 1D plant, or a shot IPOPT cannot finish,
returns None and the caller keeps the slew-limited S-curve.
"""

from __future__ import annotations

import time

import numpy as np


def _trivial(model) -> bool:
    return int(model.n_state) <= 1


def plan_expression(model, start, goal, max_steps: int, deadline_s: float):
    started = time.perf_counter()
    if _trivial(model):
        return None
    try:
        import casadi as ca
    except Exception:
        return None
    count = int(min(12, max(4, max_steps // 6)))
    start = np.asarray(start, dtype=float).reshape(model.n_state)
    goal = np.asarray(goal, dtype=float).reshape(model.n_state)
    bounds = model.bounds
    flow = model.f_disc()
    disturbance = np.zeros(model.n_disturbance)
    states = ca.SX.sym("Xc", model.n_state, count + 1)
    inputs = ca.SX.sym("Uc", model.n_input, count)
    cost = 0
    defects = [states[:, 0] - ca.DM(start)]
    lower = [0.0] * model.n_state
    upper = [0.0] * model.n_state
    for stage in range(count):
        nxt = flow(states[:, stage], inputs[:, stage], disturbance)
        defects.append(states[:, stage + 1] - nxt)
        lower.extend([0.0] * model.n_state)
        upper.extend([0.0] * model.n_state)
        if stage == 0:
            delta = inputs[:, stage]
        else:
            delta = inputs[:, stage] - inputs[:, stage - 1]
        defects.append(delta)
        lower.extend(list(np.asarray(bounds.slew_min, dtype=float)))
        upper.extend(list(np.asarray(bounds.slew_max, dtype=float)))
        error = states[:, stage] - ca.DM(goal)
        cost = cost + ca.sumsqr(error)
    cost = cost + 8.0 * ca.sumsqr(states[:, count] - ca.DM(goal))
    decision = ca.vertcat(ca.vec(states), ca.vec(inputs))
    nlp = {"x": decision, "f": cost, "g": ca.vertcat(*defects)}
    solver = ca.nlpsol(
        "expression_collocation",
        "ipopt",
        nlp,
        {
            "ipopt": {
                "max_iter": 60,
                "max_cpu_time": max(0.05, min(0.45, float(deadline_s) * 0.6)),
                "print_level": 0,
                "sb": "yes",
            },
            "print_time": False,
            "error_on_fail": False,
        },
    )
    state_guess = np.linspace(start, goal, count + 1).T
    input_guess = np.zeros((model.n_input, count))
    guess = np.concatenate(
        [
            np.asfortranarray(state_guess).reshape(-1, order="F"),
            np.asfortranarray(input_guess).reshape(-1, order="F"),
        ]
    )
    lower_x = np.concatenate(
        [
            np.full(model.n_state * (count + 1), -1.0e6),
            np.tile(np.asarray(bounds.input_min, dtype=float), count),
        ]
    )
    upper_x = np.concatenate(
        [
            np.full(model.n_state * (count + 1), 1.0e6),
            np.tile(np.asarray(bounds.input_max, dtype=float), count),
        ]
    )
    try:
        solved = solver(
            x0=guess,
            lbx=lower_x,
            ubx=upper_x,
            lbg=np.asarray(lower, dtype=float),
            ubg=np.asarray(upper, dtype=float),
        )
    except Exception:
        return None
    stats = solver.stats()
    if not bool(stats.get("success")):
        return None
    decision_value = np.asarray(solved["x"], dtype=float).reshape(-1)
    state_count = model.n_state * (count + 1)
    states_out = decision_value[:state_count].reshape((model.n_state, count + 1), order="F").T
    inputs_out = decision_value[state_count:].reshape((model.n_input, count), order="F").T
    if not np.all(np.isfinite(states_out)) or not np.all(np.isfinite(inputs_out)):
        return None
    from autotunempc_sample.planner.process_shaper import _result, _roll

    replay = _roll(model, start, inputs_out)
    if not np.allclose(replay, states_out, atol=1.0e-4):
        return None
    miss = float(np.linalg.norm(replay[-1] - goal))
    travel = float(np.linalg.norm(goal - start))
    if miss > max(0.15, 0.25 * max(travel, 1.0e-6)):
        return None
    return _result(
        "expression_collocation",
        states_out,
        inputs_out,
        float(model.dt),
        started,
        True,
        "",
    )
