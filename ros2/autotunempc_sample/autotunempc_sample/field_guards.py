"""Latency compensation, goal stop-latch, multi-tier fallback, watchdog hysteresis, and health telemetry.

The package copies this file. The closed-loop simulator does not use it, so
the benchmark gates stay on the solver command.
"""

from __future__ import annotations

import json
import math

import numpy as np


HEALTH_OK = "OK"
HEALTH_SHIFTED_FALLBACK = "SHIFTED_FALLBACK"
HEALTH_ODOM_TIMEOUT = "ODOM_TIMEOUT"
HEALTH_BLOCKED = "BLOCKED"
HEALTH_ESTOP = "ESTOP"
HEALTH_STATES = (
    HEALTH_OK,
    HEALTH_SHIFTED_FALLBACK,
    HEALTH_ODOM_TIMEOUT,
    HEALTH_BLOCKED,
    HEALTH_ESTOP,
)


def _wrap(angle: float) -> float:
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def _slew_toward(previous, target, u_min, u_max, du_min, du_max) -> np.ndarray:
    """Move ``previous`` toward ``target`` while respecting input and slew bounds."""

    goal = np.asarray(target, dtype=float).reshape(-1)
    nu = goal.size
    lo_u = np.asarray(u_min, dtype=float).reshape(nu)
    hi_u = np.asarray(u_max, dtype=float).reshape(nu)
    lo_du = np.asarray(du_min, dtype=float).reshape(nu)
    hi_du = np.asarray(du_max, dtype=float).reshape(nu)
    try:
        prev = np.asarray(previous, dtype=float).reshape(nu)
    except (TypeError, ValueError):
        prev = goal.copy()
    if not np.all(np.isfinite(prev)):
        prev = goal.copy()
    if not np.all(np.isfinite(goal)):
        goal = np.zeros(nu, dtype=float)
    stepped = np.clip(goal, prev + lo_du, prev + hi_du)
    return np.clip(stepped, lo_u, hi_u)


class ShiftedHorizonFallback:
    """Multi-tier fallback using the last valid control horizon ``u[0..N-1]``.

    - Tier 0 (``OK``): valid finite solve within budget; caches ``u[0..N-1]``.
    - Tier 1 (``SHIFTED_FALLBACK``): on solver overrun, non-convergence, or NaN,
      steps through the shifted tail ``u[1], u[2], ...`` while smoothly ramping
      toward ``stop_command`` within input and slew limits.
    - Tier 2 (``ESTOP``): once consecutive faults exceed ``max_steps`` (or no
      valid tail exists), smoothly decelerates to ``stop_command`` and latches
      ``stopped=True`` until a valid solve recovers.
    """

    def __init__(self) -> None:
        self._horizon: np.ndarray | None = None
        self.consecutive_fallbacks: int = 0
        self.total_fallbacks: int = 0
        self.last_reason: str = ""

    def update_valid(self, control_horizon) -> None:
        arr = np.asarray(control_horizon, dtype=float)
        if arr.ndim == 1:
            arr = arr.reshape(1, -1)
        if arr.ndim == 2 and arr.shape[0] >= 1 and arr.shape[1] >= 1 and np.all(np.isfinite(arr)):
            self._horizon = arr.copy()
        self.consecutive_fallbacks = 0
        self.last_reason = ""

    def clear_horizon(self) -> None:
        self._horizon = None
        self.consecutive_fallbacks = 0

    def step_fallback(
        self,
        previous,
        stop_command,
        u_min,
        u_max,
        du_min,
        du_max,
        max_steps: int,
        *,
        reason: str = "infeasible",
    ) -> tuple[np.ndarray, str, bool]:
        stop = np.asarray(stop_command, dtype=float).reshape(-1)
        self.consecutive_fallbacks += 1
        self.total_fallbacks += 1
        self.last_reason = str(reason or "infeasible")
        limit = max(0, int(max_steps))
        if (
            self.consecutive_fallbacks <= limit
            and self._horizon is not None
            and self._horizon.shape[0] >= 1
            and self._horizon.shape[1] == stop.size
        ):
            idx = min(self.consecutive_fallbacks, self._horizon.shape[0] - 1)
            tail = self._horizon[idx]
            ramp = max(0.0, 1.0 - float(self.consecutive_fallbacks) / float(limit + 1))
            target = stop + ramp * (tail - stop)
            cmd = _slew_toward(previous, target, u_min, u_max, du_min, du_max)
            return cmd, HEALTH_SHIFTED_FALLBACK, False
        cmd = _slew_toward(previous, stop, u_min, u_max, du_min, du_max)
        return cmd, HEALTH_ESTOP, True


class OdomWatchdog:
    """Odometry timeout & sensor-degradation watchdog with explicit hysteresis.

    - Rejects non-finite pose/twist samples and sudden twist spikes.
    - Enters ``ODOM_TIMEOUT`` when ``now - last_valid_s > timeout_s`` or after
      ``spike_limit`` consecutive corrupted/spiked packets.
    - Requires ``recovery_samples`` consecutive valid packets arriving within
      ``timeout_s * recovery_ratio`` before exiting ``ODOM_TIMEOUT``, preventing
      velocity chatter on noisy or intermittent links.
    - Smoothly ramps commands toward ``stop_command`` within slew limits while
      timed out.
    """

    def __init__(
        self,
        timeout_s: float = 0.15,
        *,
        recovery_samples: int = 3,
        recovery_ratio: float = 0.85,
        max_twist_jump: float = 8.0,
        spike_limit: int = 3,
        max_pose_jump_m: float = 1.5,
        max_speed_mps: float = 3.0,
        position_axes: int = 2,
    ) -> None:
        self.timeout_s = max(1.0e-3, float(timeout_s))
        self.recovery_samples = max(1, int(recovery_samples))
        self.recovery_ratio = min(0.95, max(0.25, float(recovery_ratio)))
        self.max_twist_jump = max(0.5, float(max_twist_jump))
        self.spike_limit = max(1, int(spike_limit))
        self.max_pose_jump_m = max(0.25, float(max_pose_jump_m))
        self.max_speed_mps = max(0.5, float(max_speed_mps))
        self.position_axes = max(1, int(position_axes))
        self.last_valid_s: float | None = None
        self.last_pose: np.ndarray | None = None
        self.last_twist: np.ndarray | None = None
        self._candidate_pose: np.ndarray | None = None
        self._candidate_time_s: float | None = None
        self._candidate_streak: int = 0
        self.relocalized: bool = False
        self.teleport_events: int = 0
        self.seen_once: bool = False
        self.timed_out: bool = True
        self.degraded: bool = False
        self.consecutive_bad: int = 0
        self.recovery_streak: int = 0
        self.timeout_events: int = 0

    def consume_relocalized(self) -> bool:
        flag = bool(self.relocalized)
        self.relocalized = False
        return flag

    def on_odom(self, now: float, pose_values, twist_values=None) -> bool:
        try:
            now_f = float(now)
        except (TypeError, ValueError):
            return self._record_bad()
        if not math.isfinite(now_f):
            return self._record_bad()
        try:
            pose = np.asarray(pose_values, dtype=float).reshape(-1)
        except (TypeError, ValueError):
            pose = np.array([math.nan])
        if pose.size == 0 or not np.all(np.isfinite(pose)):
            return self._record_bad()
        twist = None
        if twist_values is not None:
            try:
                twist = np.asarray(twist_values, dtype=float).reshape(-1)
            except (TypeError, ValueError):
                twist = np.array([math.nan])
            if twist.size == 0 or not np.all(np.isfinite(twist)):
                return self._record_bad()
            if (
                self.last_twist is not None
                and self.last_twist.shape == twist.shape
                and float(np.linalg.norm(twist - self.last_twist)) > self.max_twist_jump
            ):
                return self._record_bad()
        pos_axes = min(self.position_axes, pose.size)
        if self.last_pose is not None and self.last_pose.shape == pose.shape:
            dt_gap = (now_f - float(self.last_valid_s)) if self.last_valid_s is not None else 0.0
            dt_eff = max(0.0, dt_gap)
            jump_limit = max(self.max_pose_jump_m, self.max_speed_mps * dt_eff + 0.5)
            jump_dist = float(np.linalg.norm(pose[:pos_axes] - self.last_pose[:pos_axes]))
            if jump_dist > jump_limit:
                if self._candidate_pose is not None and self._candidate_pose.shape == pose.shape:
                    cand_dt = (now_f - float(self._candidate_time_s)) if self._candidate_time_s is not None else 0.0
                    cand_eff = max(0.0, cand_dt)
                    cand_limit = max(self.max_pose_jump_m, self.max_speed_mps * cand_eff + 0.5)
                    cand_dist = float(np.linalg.norm(pose[:pos_axes] - self._candidate_pose[:pos_axes]))
                    cand_gap_ok = (self._candidate_time_s is None) or (
                        0.0 <= cand_dt <= self.timeout_s * self.recovery_ratio
                    )
                    if cand_dist <= cand_limit and cand_gap_ok:
                        self._candidate_streak += 1
                        self._candidate_pose = pose.copy()
                        self._candidate_time_s = now_f
                    else:
                        self._candidate_pose = pose.copy()
                        self._candidate_time_s = now_f
                        self._candidate_streak = 1
                else:
                    self.teleport_events += 1
                    self._candidate_pose = pose.copy()
                    self._candidate_time_s = now_f
                    self._candidate_streak = 1
                if self._candidate_streak >= self.recovery_samples + 1:
                    self.last_pose = pose.copy()
                    self.last_valid_s = now_f
                    if twist is not None:
                        self.last_twist = twist.copy()
                    self._candidate_pose = None
                    self._candidate_time_s = None
                    self._candidate_streak = 0
                    self.consecutive_bad = 0
                    self.timed_out = False
                    self.degraded = False
                    self.recovery_streak = self.recovery_samples
                    self.relocalized = True
                    return True
                return self._record_bad()
        self._candidate_pose = None
        self._candidate_time_s = None
        self._candidate_streak = 0
        if twist is not None:
            self.last_twist = twist.copy()
        self.last_pose = pose.copy()
        self.consecutive_bad = 0
        prev_valid = self.last_valid_s
        self.last_valid_s = now_f
        if not self.seen_once:
            self.seen_once = True
            self.timed_out = False
            self.degraded = False
            self.recovery_streak = self.recovery_samples
            return True
        if self.timed_out:
            gap_ok = (prev_valid is None) or (0.0 <= (now_f - prev_valid) <= self.timeout_s * self.recovery_ratio)
            self.recovery_streak = (self.recovery_streak + 1) if gap_ok else 1
            if self.recovery_streak >= self.recovery_samples:
                self.timed_out = False
                self.degraded = False
        else:
            self.recovery_streak = self.recovery_samples
        return True

    def _record_bad(self) -> bool:
        self.consecutive_bad += 1
        self.recovery_streak = 0
        if self.consecutive_bad >= self.spike_limit:
            if not self.timed_out:
                self.timeout_events += 1
            self.timed_out = True
            self.degraded = True
        return False

    def evaluate(
        self,
        now: float,
        previous,
        stop_command,
        u_min,
        u_max,
        du_min,
        du_max,
    ) -> tuple[bool, np.ndarray, float]:
        if self.last_valid_s is None:
            self.timed_out = True
            self.recovery_streak = 0
            ramped = _slew_toward(previous, stop_command, u_min, u_max, du_min, du_max)
            return False, ramped, math.inf
        age_s = max(0.0, float(now) - float(self.last_valid_s))
        if age_s > self.timeout_s:
            if not self.timed_out:
                self.timeout_events += 1
            self.timed_out = True
            self.recovery_streak = 0
        if self.timed_out:
            ramped = _slew_toward(previous, stop_command, u_min, u_max, du_min, du_max)
            return False, ramped, age_s
        return True, np.asarray(previous, dtype=float).reshape(-1), age_s

    def reset(self) -> None:
        self.last_valid_s = None
        self.last_pose = None
        self.last_twist = None
        self._candidate_pose = None
        self._candidate_time_s = None
        self._candidate_streak = 0
        self.relocalized = False
        self.seen_once = False
        self.timed_out = True
        self.degraded = False
        self.consecutive_bad = 0
        self.recovery_streak = 0


def format_health_payload(
    *,
    state: str,
    solve_ms: float,
    fallback_count: int,
    consecutive_fallbacks: int = 0,
    odom_age_ms: float | None = None,
    budget_ms: float = 100.0,
    solve_ms_p95: float | None = None,
    wcet_ms: float | None = None,
    goal_latched: bool = False,
    backend: str = "ipopt",
    tick: int = 0,
    reason: str = "",
) -> str:
    """Serialize the ``/mpc/health`` safety heartbeat as compact JSON."""

    def _clean(value: float | None) -> float | None:
        if value is None or not math.isfinite(float(value)):
            return None
        return round(float(value), 3)

    status = str(state) if state in HEALTH_STATES else HEALTH_ESTOP
    payload = {
        "state": status,
        "solve_ms": _clean(solve_ms) or 0.0,
        "solve_ms_p95": _clean(solve_ms_p95),
        "wcet_ms": _clean(wcet_ms),
        "budget_ms": _clean(budget_ms) or 0.0,
        "fallback_count": int(fallback_count),
        "consecutive_fallbacks": int(consecutive_fallbacks),
        "odom_age_ms": _clean(odom_age_ms),
        "goal_latched": bool(goal_latched),
        "backend": str(backend or "ipopt"),
        "tick": int(tick),
        "reason": str(reason or ""),
    }
    return json.dumps(payload, separators=(",", ":"))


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
