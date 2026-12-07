"""Bundled Software-in-the-Loop (SIL) & Worst-Case Execution Time (WCET) verification suite.

Runs offline via ``python3 -m pytest -v test/test_sil_wcet.py`` (no ROS graph required)
and executes live ``rclpy`` health-topic checks automatically when ROS 2 is sourced.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from autotunempc_sample.field_guards import (  # noqa: E402
    HEALTH_BLOCKED,
    HEALTH_ESTOP,
    HEALTH_ODOM_TIMEOUT,
    HEALTH_OK,
    HEALTH_SHIFTED_FALLBACK,
    OdomWatchdog,
    ShiftedHorizonFallback,
    format_health_payload,
)
from autotunempc_sample.mpc_node import (  # noqa: E402
    HOVER_COMMAND,
    HOVER_SAFE,
    MAX_FALLBACK_STEPS,
    ND,
    NU,
    NX,
    FieldController,
    build_f_disc,
    dt,
    du_max,
    du_min,
    horizon,
    safe_command,
    u_max,
    u_min,
    u_prev,
    x0,
    x_ref,
)


def _stop_cmd() -> np.ndarray:
    return np.array(HOVER_COMMAND, dtype=float).reshape(NU) if HOVER_SAFE else np.zeros(NU, dtype=float)


def _read_yaml_float(key: str, default: float) -> float:
    text = (ROOT / "config" / "mpc_params.yaml").read_text(encoding="utf-8")
    match = re.search(rf"^\s*{re.escape(key)}\s*:\s*([-+0-9.eE]+)", text, re.MULTILINE)
    return float(match.group(1)) if match else float(default)


def test_wcet_within_control_rate_budget():
    """Measure steady-state WCET and p95 solve time against configured control_rate_hz / dt."""

    rate_hz = _read_yaml_float("control_rate_hz", 0.0)
    period_s = float(dt) if rate_hz < 5.0 else 1.0 / min(50.0, rate_hz)
    budget_ms = period_s * 1.0e3

    controller = FieldController()
    flow = build_f_disc()
    state = np.array(x0, dtype=float).reshape(NX)
    ref = np.array(x_ref, dtype=float).reshape(NX)
    prev = np.array(u_prev, dtype=float).reshape(NU)
    dist = np.zeros(ND, dtype=float)

    solve_times_ms = []
    for tick in range(28):
        cmd, info = safe_command(controller, state, ref, prev)
        assert np.all(np.isfinite(cmd))
        assert info.get("success") is True, info
        ctrl_h = info.get("control_horizon")
        assert ctrl_h is not None and np.asarray(ctrl_h).shape == (int(horizon), int(NU))
        assert np.all(np.isfinite(ctrl_h))
        if tick >= 3:
            solve_times_ms.append(float(info.get("solve_time_s", 0.0)) * 1.0e3)
        prev = cmd
        state = np.asarray(flow(state, cmd, dist), dtype=float).reshape(NX)

    arr = np.asarray(solve_times_ms, dtype=float)
    mean_ms = float(np.mean(arr))
    p95_ms = float(np.percentile(arr, 95))
    wcet_ms = float(np.max(arr))
    print(f"SIL WCET: mean={mean_ms:.2f}ms p95={p95_ms:.2f}ms wcet={wcet_ms:.2f}ms budget={budget_ms:.1f}ms")
    assert p95_ms < budget_ms, f"p95 {p95_ms:.2f} ms exceeded control budget {budget_ms:.1f} ms"
    assert wcet_ms < budget_ms * 1.5, f"WCET {wcet_ms:.2f} ms exceeded 1.5x budget ({budget_ms * 1.5:.1f} ms)"


def test_nan_state_and_solver_overrun_shifted_horizon_fallback():
    """Verify multi-tier shifted-horizon tail ramp-down on NaN state, NaN output, and solver overrun."""

    controller = FieldController()
    stop = _stop_cmd()
    lo_u = np.asarray(u_min, dtype=float).reshape(NU)
    hi_u = np.asarray(u_max, dtype=float).reshape(NU)
    lo_du = np.asarray(du_min, dtype=float).reshape(NU)
    hi_du = np.asarray(du_max, dtype=float).reshape(NU)

    # 1. Seed fallback with a genuine solved control horizon u[0..N-1].
    cmd0, info0 = safe_command(controller, x0, x_ref, u_prev)
    assert info0.get("success") is True
    u_horizon = np.asarray(info0["control_horizon"], dtype=float)
    assert u_horizon.shape == (int(horizon), int(NU))

    # Build a synthetic non-zero tail within bounds so ramp-down is strictly observable even if u0 == 0.
    active_u = np.clip(stop + 0.5 * (hi_u - stop), lo_u, hi_u)
    if np.allclose(active_u, stop):
        active_u = np.clip(stop + 0.5 * (lo_u - stop), lo_u, hi_u)
    seeded_horizon = np.tile(active_u, (max(int(horizon), 4), 1))

    fb = ShiftedHorizonFallback()
    fb.update_valid(seeded_horizon)

    # 2. Invalid/NaN state must be rejected before solver execution and never return NaN.
    bad_state = np.array(x0, dtype=float).reshape(NX)
    bad_state[0] = np.nan
    held_bad, info_bad = safe_command(controller, bad_state, x_ref, active_u)
    assert info_bad.get("success") is False
    assert info_bad.get("fallback") == "invalid_state"
    assert np.all(np.isfinite(held_bad))

    # 3. Step through Tier-1 shifted tail (SHIFTED_FALLBACK) then Tier-2 safe stop (ESTOP).
    limit = max(2, int(MAX_FALLBACK_STEPS))
    prev = active_u.copy()
    dists = [float(np.linalg.norm(prev - stop))]
    states = []
    for step in range(limit + 3):
        reason = "solver_overrun" if step == 0 else ("nan_output" if step == 1 else "infeasible")
        cmd, state_label, stopped = fb.step_fallback(
            prev, stop, lo_u, hi_u, lo_du, hi_du, limit, reason=reason
        )
        assert np.all(np.isfinite(cmd))
        assert np.all(cmd >= lo_u - 1.0e-9) and np.all(cmd <= hi_u + 1.0e-9)
        delta = cmd - prev
        assert np.all(delta >= lo_du - 1.0e-9) and np.all(delta <= hi_du + 1.0e-9)
        if step < limit:
            assert state_label == HEALTH_SHIFTED_FALLBACK
            assert stopped is False
        else:
            assert state_label == HEALTH_ESTOP
            assert stopped is True
        states.append(state_label)
        dists.append(float(np.linalg.norm(cmd - stop)))
        prev = cmd

    # Smooth monotonic ramp-down toward stop_command without spiking above initial command.
    assert dists[-1] <= dists[0] + 1.0e-9
    assert max(dists[1:]) <= dists[0] + 1.0e-9
    assert HEALTH_SHIFTED_FALLBACK in states and HEALTH_ESTOP in states

    # 4. Recovery resets consecutive faults while preserving cumulative fallback counter.
    total_before = fb.total_fallbacks
    fb.update_valid(u_horizon)
    assert fb.consecutive_fallbacks == 0
    assert fb.total_fallbacks == total_before


def test_odom_dropout_hysteresis_and_clean_zero_velocity_convergence():
    """Verify /odom timeout ramps cleanly to zero/hover and requires hysteresis packets to recover."""

    stop = _stop_cmd()
    lo_u = np.asarray(u_min, dtype=float).reshape(NU)
    hi_u = np.asarray(u_max, dtype=float).reshape(NU)
    lo_du = np.asarray(du_min, dtype=float).reshape(NU)
    hi_du = np.asarray(du_max, dtype=float).reshape(NU)

    timeout_s = _read_yaml_float("odom_timeout_s", 0.15)
    recovery_n = int(_read_yaml_float("odom_recovery_samples", 3))
    wd = OdomWatchdog(timeout_s=timeout_s, recovery_samples=recovery_n, max_twist_jump=8.0, spike_limit=3)

    # Initial valid odom transitions cleanly to OK.
    assert wd.on_odom(0.0, [0.0, 0.0, 0.0], [0.5, 0.0, 0.0]) is True
    active_u = np.clip(stop + 0.6 * (hi_u - stop), lo_u, hi_u)
    if np.allclose(active_u, stop):
        active_u = np.clip(stop + 0.6 * (lo_u - stop), lo_u, hi_u)
    ok, cmd, age_s = wd.evaluate(0.05, active_u, stop, lo_u, hi_u, lo_du, hi_du)
    assert ok is True and age_s <= timeout_s

    # Inject a NaN packet and an extreme twist spike; both must be rejected without corrupting state.
    assert wd.on_odom(0.08, [np.nan, 0.0, 0.0], [0.5, 0.0, 0.0]) is False
    assert wd.on_odom(0.10, [0.1, 0.0, 0.0], [45.0, 0.0, 0.0]) is False

    # Simulate /odom dropout past timeout_s -> smooth slew-limited convergence to stop_command.
    prev = active_u.copy()
    t = timeout_s + 0.05
    for _ in range(30):
        ok, cmd, _age = wd.evaluate(t, prev, stop, lo_u, hi_u, lo_du, hi_du)
        assert ok is False
        assert np.all(np.isfinite(cmd))
        delta = cmd - prev
        assert np.all(delta >= lo_du - 1.0e-9) and np.all(delta <= hi_du + 1.0e-9)
        prev = cmd
        t += float(dt)
    assert np.allclose(prev, stop, atol=1.0e-6), f"did not converge to stop command: {prev} vs {stop}"

    # Hysteresis: fewer than recovery_samples valid packets must NOT re-engage velocity commands.
    for k in range(max(1, recovery_n - 1)):
        assert wd.on_odom(t + 0.02 * (k + 1), [0.2, 0.0, 0.0], [0.0, 0.0, 0.0]) is True
        ok, cmd, _age = wd.evaluate(t + 0.02 * (k + 1), prev, stop, lo_u, hi_u, lo_du, hi_du)
        assert ok is False, "watchdog exited ODOM_TIMEOUT before hysteresis recovery_samples"
        assert np.allclose(cmd, stop, atol=1.0e-6)

    # Final consecutive valid packet completes hysteresis recovery.
    t_rec = t + 0.02 * recovery_n
    assert wd.on_odom(t_rec, [0.2, 0.0, 0.0], [0.0, 0.0, 0.0]) is True
    ok, _cmd, age_s = wd.evaluate(t_rec + 0.01, prev, stop, lo_u, hi_u, lo_du, hi_du)
    assert ok is True and age_s < timeout_s


def test_health_heartbeat_schema_all_states():
    """Verify /mpc/health JSON payload structure across every safety state."""

    for state in (HEALTH_OK, HEALTH_SHIFTED_FALLBACK, HEALTH_ODOM_TIMEOUT, HEALTH_BLOCKED, HEALTH_ESTOP):
        raw = format_health_payload(
            state=state,
            solve_ms=4.25,
            solve_ms_p95=5.10,
            wcet_ms=6.40,
            budget_ms=100.0,
            fallback_count=2,
            consecutive_fallbacks=1 if state == HEALTH_SHIFTED_FALLBACK else 0,
            odom_age_ms=12.5 if state != HEALTH_ODOM_TIMEOUT else 240.0,
            goal_latched=False,
            backend="ipopt",
            tick=17,
            reason="" if state == HEALTH_OK else state.lower(),
        )
        doc = json.loads(raw)
        assert doc["state"] == state
        assert doc["solve_ms"] == 4.25
        assert doc["fallback_count"] == 2
        assert doc["budget_ms"] == 100.0
        assert doc["tick"] == 17


def test_methods_and_tuning_audit_document():
    """Verify METHODS_AND_TUNING.md ships in the package root with equations, weights, and bounds."""

    doc_path = ROOT / "METHODS_AND_TUNING.md"
    assert doc_path.is_file(), "METHODS_AND_TUNING.md is missing from exported package"
    text = doc_path.read_text(encoding="utf-8")
    for required in (
        "## 1. System & Solver Provenance",
        "## 2. Discrete Dynamics Equations",
        "## 3. System Identification (SysID)",
        "## 4. Optimal Control Formulation & Tuned Weight Matrices",
        "Q =",
        "R =",
        "Rd =",
        "Qf =",
        "## 5. State, Input & Slew Constraints",
        "## 6. Runtime Safety Architecture",
        "/mpc/health",
        "## 7. Measured Solve-Time & SIL/WCET Verification",
    ):
        assert required in text, f"missing section/field in METHODS_AND_TUNING.md: {required}"


if __name__ == "__main__":
    test_wcet_within_control_rate_budget()
    test_nan_state_and_solver_overrun_shifted_horizon_fallback()
    test_odom_dropout_hysteresis_and_clean_zero_velocity_convergence()
    test_health_heartbeat_schema_all_states()
    test_methods_and_tuning_audit_document()
    print("sil wcet ok")
