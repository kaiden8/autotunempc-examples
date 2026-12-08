"""Kinodynamic planning for the try-page plants.

``plan`` is the only entry point the simulator should call. It returns a
trajectory that has already been replayed through the plant, or a specific
reason the goal cannot be reached.
"""

from __future__ import annotations

import time

import numpy as np

from autotunempc_sample.planner.dynamics import DynamicsModel
from autotunempc_sample.planner.collision import plant_key
from autotunempc_sample.planner.process_shaper import plan_process
from autotunempc_sample.planner.quad3d_minsnap import plan_quad
from autotunempc_sample.planner.result import PlanResult
from autotunempc_sample.planner.se2_hybrid_astar import plan_se2


_SE2 = {
    "icr_skid_steer",
    "ackermann",
    "unicycle",
    "unicycle_kinematics",
    "unicycle_accel",
    "turtlebot4",
    "clearpath_jackal",
    "f1tenth_ackermann",
    "generic_rover",
    "marine_usv",
}
_QUAD = {"quadrotor_3d", "quadrotor"}


def plan(
    model: DynamicsModel,
    start,
    goal,
    obstacles=None,
    *,
    corridor_half_width: float | None = None,
    max_steps: int = 140,
    pattern: str | None = None,
    deadline_s: float = 1.5,
    fidelity: str | None = None,
) -> PlanResult:
    started = time.perf_counter()
    key = plant_key(model)
    try:
        if key in _SE2:
            result = plan_se2(
                model,
                start,
                goal,
                obstacles,
                corridor_half_width=corridor_half_width,
                max_steps=max_steps,
                deadline_s=deadline_s,
                fidelity=fidelity,
            )
        elif key in _QUAD:
            result = plan_quad(
                model,
                start,
                goal,
                obstacles,
                max_steps=max_steps,
                pattern=pattern,
                deadline_s=deadline_s,
            )
        else:
            result = plan_process(model, start, goal, max_steps=max_steps, deadline_s=deadline_s)
    except Exception as exc:
        state = np.asarray(start, dtype=float).reshape(1, -1)
        result = PlanResult(
            False,
            f"planner failed: {exc}",
            state,
            np.zeros((0, model.n_input)),
            np.zeros(1),
            (time.perf_counter() - started) * 1000.0,
            "planner",
            -1.0,
            0.0,
        )
    elapsed = (time.perf_counter() - started) * 1000.0
    if elapsed > result.plan_ms:
        result.plan_ms = elapsed
    return result


__all__ = ["PlanResult", "plan"]
