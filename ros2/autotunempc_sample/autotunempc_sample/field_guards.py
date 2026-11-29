"""Latency compensation and a goal stop-latch for the exported ROS 2 node.

The package copies this file. The closed-loop simulator does not use it, so
the benchmark gates stay on the solver command.
"""

from __future__ import annotations

import math

import numpy as np


def _wrap(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def predict_solve_state(state, command, seconds: float, dt: float, step, heading_index: int = -1):
    """Roll ``state`` forward by ``seconds`` under the last applied command.

    The discrete model advances in steps of ``dt``. A half step or more rounds
    up. ``seconds`` is the previous solve wall time plus ``transport_delay_s``.
    Callers skip this when ``actuator_delay_steps > 0``, because that FIFO
    already rolls the measured state forward.
    """

    predicted = np.asarray(state, dtype=float).reshape(-1).copy()
    held = np.asarray(command, dtype=float).reshape(-1)
    if float(seconds) <= 1.0e-9 or float(dt) <= 1.0e-9:
        return predicted
    count = int(math.floor(float(seconds) / float(dt) + 0.5))
    for _ in range(max(0, count)):
        predicted = np.asarray(step(predicted, held), dtype=float).reshape(predicted.shape)
        if int(heading_index) >= 0:
            predicted[int(heading_index)] = _wrap(float(predicted[int(heading_index)]))
    return predicted


def goal_latch(
    state,
    reference,
    latched: bool,
    pos_tol: float,
    yaw_tol: float,
    reengage_factor: float,
    stop_command,
    heading_index: int = -1,
    position_axes: int = 2,
):
    """Hold a stop inside the goal box, and release only outside ``factor * tol``.

    Returns ``(latched, command)``. ``command`` is ``None`` when MPC should run.
    """

    measured = np.asarray(state, dtype=float).reshape(-1)
    goal = np.asarray(reference, dtype=float).reshape(-1)
    axes = max(1, min(int(position_axes), measured.size, goal.size))
    position = float(np.linalg.norm(measured[:axes] - goal[:axes]))
    yaw = 0.0
    index = int(heading_index)
    if index >= 0 and index < measured.size and index < goal.size:
        yaw = abs(_wrap(float(measured[index] - goal[index])))
    factor = max(1.0, float(reengage_factor))
    inside = position <= float(pos_tol) and yaw <= float(yaw_tol)
    outside = position > factor * float(pos_tol) or yaw > factor * float(yaw_tol)
    if latched and not outside:
        return True, np.asarray(stop_command, dtype=float).copy()
    if (not latched) and inside:
        return True, np.asarray(stop_command, dtype=float).copy()
    return False, None
