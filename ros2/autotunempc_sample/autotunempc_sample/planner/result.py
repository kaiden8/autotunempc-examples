"""Structured result of one kinodynamic plan."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class PlanResult:
    feasible: bool
    reason: str
    X_ref: np.ndarray
    U_ref: np.ndarray
    t_ref: np.ndarray
    plan_ms: float
    planner_name: str
    min_clearance_m: float
    inflated_radius_m: float
    corridors: list | None = None
    footprint_circles: list | None = None

    def as_json(self) -> dict:
        return {
            "feasible": bool(self.feasible),
            "reason": self.reason,
            "plan_ms": float(self.plan_ms),
            "planner_name": self.planner_name,
            "min_clearance_m": None if not np.isfinite(self.min_clearance_m) else float(self.min_clearance_m),
            "inflated_radius_m": float(self.inflated_radius_m),
            "planned_path": np.asarray(self.X_ref, dtype=float).tolist(),
            "corridors": self.corridors or [],
            "footprint_circles": self.footprint_circles or [],
        }
