"""Plant adapter for the vendored kinodynamic planner."""

from __future__ import annotations

import numpy as np


class BoundSet:
    def __init__(self, state_min, state_max, input_min, input_max, slew_min, slew_max):
        self.state_min = np.asarray(state_min, dtype=float)
        self.state_max = np.asarray(state_max, dtype=float)
        self.input_min = np.asarray(input_min, dtype=float)
        self.input_max = np.asarray(input_max, dtype=float)
        self.slew_min = np.asarray(slew_min, dtype=float)
        self.slew_max = np.asarray(slew_max, dtype=float)


class UnicycleKinematicModel:
    plant_name = "unicycle_kinematics"

    def __init__(self, flow):
        self.n_state = 3
        self.n_input = 2
        self.n_disturbance = 2
        self.dt = 0.1
        self.horizon = 12
        self.speed_floor_smoothing = 0.001
        self.bounds = BoundSet(
            [-1000000.0, -1000000.0, -1000000.0],
            [1000000.0, 1000000.0, 1000000.0],
            [0.0, -1.2],
            [1.2, 1.2],
            [-0.7, -0.8],
            [0.7, 0.8],
        )
        self._flow = flow

    def f_disc(self):
        return self._flow

    def step(self, state, control, disturbance):
        nxt = self._flow(np.asarray(state, dtype=float), np.asarray(control, dtype=float), np.asarray(disturbance, dtype=float))
        return np.asarray(nxt, dtype=float).reshape(self.n_state)


PLANT = UnicycleKinematicModel
