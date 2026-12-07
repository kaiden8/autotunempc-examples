"""Receding-horizon replanning around the last certified kinodynamic tail.

The loop is meant to be polled at 2 to 5 Hz. A call either returns the tail
already in hand or replaces it. It does not block the controller on a failed
search: the caller keeps tracking that tail, or brakes when the tail itself
has become unsafe.
"""

from __future__ import annotations

import time

import numpy as np

from autotunempc_sample.planner.collision import footprint_for
from autotunempc_sample.planner.result import PlanResult


def body_reach(model) -> float:
    """Meters from the tracked origin to the outside of the inflated footprint."""

    body = footprint_for(model)
    offsets = np.asarray(body.offsets_m, dtype=float).reshape(-1)
    extra = float(np.max(np.abs(offsets))) if offsets.size else 0.0
    return float(body.inflation_m) + extra


def stage_halfspaces(corridors, samples, obstacles, reach: float, dim: int, tube: float = 0.35, dt: float = 0.0) -> list[dict]:
    """One convex set per predicted node: the planner box, clipped to a tube, plus obstacle tangents."""

    polys = [item for item in (corridors or []) if isinstance(item, dict) and "A" in item and "b" in item]
    rows = np.asarray(samples, dtype=float)
    if rows.ndim == 1:
        rows = rows.reshape(1, -1)
    built = []
    for stage in range(len(rows)):
        ref = rows[stage, :dim]
        lo, hi = _box_bounds(_nearest_corridor(polys, ref, dim), dim)
        lo = np.maximum(lo, ref - float(tube))
        hi = np.minimum(hi, ref + float(tube))
        hi = np.maximum(hi, lo + 1.0e-3)
        matrix = np.vstack((np.eye(dim), -np.eye(dim)))
        bound = np.concatenate((hi, -lo))
        tangent_a = []
        tangent_b = []
        ranked = []
        for item in obstacles or []:
            speed = np.array([float(item.get("vx", 0.0) or 0.0), float(item.get("vy", 0.0) or 0.0)], dtype=float)
            center = np.array([float(item["x"]), float(item["y"])], dtype=float) + speed * float(stage) * float(dt)
            obs_r = float(item.get("radius", 0.0)) + float(item.get("margin", 0.0))
            clearance = float(np.linalg.norm(ref[:2] - center)) - obs_r
            ranked.append((clearance, center, obs_r))
        ranked.sort(key=lambda entry: entry[0])
        for _clr, center, obs_r in ranked[:4]:
            delta = ref[:2] - center
            length = float(np.linalg.norm(delta))
            normal = np.array([1.0, 0.0]) if length < 1.0e-6 else delta / length
            radius = obs_r + float(reach)
            row = np.zeros(dim)
            row[:2] = -normal
            tangent_a.append(row)
            tangent_b.append(float(-normal @ center - radius))
        if tangent_a:
            matrix = np.vstack((matrix, np.asarray(tangent_a, dtype=float)))
            bound = np.concatenate((bound, np.asarray(tangent_b, dtype=float)))
        built.append({"A": matrix.tolist(), "b": bound.tolist()})
    return built


def _nearest_corridor(polys, ref: np.ndarray, dim: int):
    if not polys:
        return None
    pt = np.asarray(ref[:dim], dtype=float)
    best = polys[0]
    best_margin = float("-inf")
    best_distance = float("inf")
    for poly in polys:
        lower, upper = _box_bounds(poly, dim)
        margin = float(np.min(np.minimum(upper - pt, pt - lower)))
        center = 0.5 * (lower[:dim] + upper[:dim])
        distance = float(np.linalg.norm(center - pt))
        if margin > best_margin + 1.0e-9 or (abs(margin - best_margin) <= 1.0e-9 and distance < best_distance):
            best = poly
            best_margin = margin
            best_distance = distance
    return best


def _box_bounds(poly, dim: int) -> tuple[np.ndarray, np.ndarray]:
    lower = np.full(dim, -1.0e6)
    upper = np.full(dim, 1.0e6)
    if not poly:
        return lower, upper
    matrix = np.asarray(poly["A"], dtype=float)
    bound = np.asarray(poly["b"], dtype=float).reshape(-1)
    for row, rhs in zip(matrix, bound):
        width = min(dim, len(row))
        for axis in range(width):
            if abs(float(row[axis])) < 0.5:
                continue
            others = max((abs(float(row[j])) for j in range(width) if j != axis), default=0.0)
            if others > 0.25:
                continue
            edge = float(rhs) / float(row[axis])
            if float(row[axis]) > 0.0:
                upper[axis] = min(upper[axis], edge)
            else:
                lower[axis] = max(lower[axis], edge)
    return lower, upper


class ReplanLoop:
    def __init__(self, tube_radius_m: float = 0.55, min_period_s: float = 0.2) -> None:
        self.tube_radius_m = float(tube_radius_m)
        self.min_period_s = float(min_period_s)
        self.tail: PlanResult | None = None
        self.replan_count = 0
        self.replan_steps: list[int] = []
        self.max_replan_ms = 0.0
        self.blocked = False
        self._last_attempt_s = -1.0e9

    def bind(self, result: PlanResult) -> None:
        self.tail = result
        self.blocked = False

    def reference_at(self, step: int) -> np.ndarray:
        if self.tail is None or self.tail.X_ref is None or len(self.tail.X_ref) == 0:
            raise RuntimeError("no certified tail")
        index = min(max(int(step), 0), len(self.tail.X_ref) - 1)
        return np.asarray(self.tail.X_ref[index], dtype=float)

    def command_window(self, step: int, horizon: int) -> np.ndarray | None:
        if self.tail is None or self.tail.U_ref is None or len(self.tail.U_ref) == 0:
            return None
        begin = min(max(int(step), 0), len(self.tail.U_ref) - 1)
        window = np.asarray(self.tail.U_ref[begin : begin + horizon], dtype=float)
        if len(window) < horizon:
            pad = np.repeat(window[-1:], horizon - len(window), axis=0)
            window = np.vstack((window, pad))
        return window

    def tracking_error(self, state: np.ndarray, step: int) -> float:
        if self.tail is None:
            return float("inf")
        ref = self.reference_at(step)
        width = min(2, len(state), len(ref))
        return float(np.linalg.norm(np.asarray(state[:width], dtype=float) - ref[:width]))

    def tail_invalid(self, step: int, obstacles, inflation_m: float, dt: float = 0.0) -> bool:
        if self.tail is None or self.tail.X_ref is None or not obstacles:
            return False
        rows = np.asarray(self.tail.X_ref[max(int(step), 0) :], dtype=float)
        if len(rows) == 0:
            return False
        for item in obstacles:
            # Match the planner: margin is a solver preference, not a second inflation.
            radius = float(item.get("radius", 0.0)) + float(inflation_m)
            speed = np.array([float(item.get("vx", 0.0) or 0.0), float(item.get("vy", 0.0) or 0.0)], dtype=float)
            stamps = np.arange(len(rows), dtype=float) * float(dt)
            center = np.array([float(item["x"]), float(item["y"])], dtype=float) + speed * stamps[:, None]
            distance = np.hypot(rows[:, 0] - center[:, 0], rows[:, 1] - center[:, 1])
            if np.any(distance < radius - 1.0e-6):
                return True
        return False

    def should_replan(self, now_s: float, state: np.ndarray, step: int, obstacles, inflation_m: float, dt: float = 0.0) -> bool:
        if self.tail is None or not self.tail.feasible:
            return True
        urgent = self.tail_invalid(step, obstacles, inflation_m, dt)
        if not urgent and now_s - self._last_attempt_s < self.min_period_s:
            return False
        if not urgent and self.tracking_error(state, step) <= self.tube_radius_m:
            return False
        self._last_attempt_s = float(now_s)
        return True

    def replan(self, model, state, goal, obstacles, step: int, **plan_kwargs) -> PlanResult:
        from autotunempc_sample.planner import plan

        started = time.perf_counter()
        self.replan_steps.append(int(step))
        result = plan(model, np.asarray(state, dtype=float), np.asarray(goal, dtype=float), obstacles, **plan_kwargs)
        elapsed_ms = (time.perf_counter() - started) * 1.0e3
        self.max_replan_ms = max(self.max_replan_ms, float(elapsed_ms))
        if result.feasible:
            self.tail = result
            self.replan_count += 1
            self.blocked = False
        else:
            inflation = float(plan_kwargs.get("inflation_m", 0.0) or 0.0)
            if inflation <= 0.0:
                try:
                    inflation = float(footprint_for(model).inflation_m)
                except Exception:
                    inflation = 0.0
            reason_l = str(result.reason or "").lower()
            fatal_reason = ("goal inside inflated obstacle" in reason_l) or ("start inside inflated obstacle" in reason_l)
            dt_val = float(getattr(model, "dt", 0.0) or 0.0)
            self.blocked = (
                fatal_reason
                or self.tail is None
                or self.tail_invalid(step, obstacles, inflation, dt=dt_val)
                or self.tail_invalid(0, obstacles, inflation, dt=dt_val)
            )
        return result

    def telemetry(self) -> dict:
        return {
            "replan_count": int(self.replan_count),
            "replan_steps": [int(step) for step in self.replan_steps],
            "max_replan_ms": float(self.max_replan_ms),
        }
