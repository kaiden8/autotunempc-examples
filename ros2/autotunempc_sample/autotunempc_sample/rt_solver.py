"""Compiled real-time NMPC beside the IPOPT web solver.

``ipopt`` stays the accurate default. ``sqp_rti`` is a warm-started CasADi
SQP method with one to three iterations per control step. ``fatrop`` is used
when this CasADi build ships the plugin and accepts the stage structure.
``codegen=True`` writes the NLP oracle with ``Function.generate`` and builds
it with ``gcc -O3 -shared -fPIC``. No acados CMake toolchain is required.

The QP solver is the first of ``qrqp``, ``osqp``, and ``qpoases`` that this
CasADi install can construct. qpOASES is the one that ships inside CasADi.
"""

from __future__ import annotations

import contextlib
import hashlib
import os
import shutil
import subprocess
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

CACHE_DIR = Path(os.environ.get("MPC_RT_CACHE", "/tmp/autotunempc_rt_cache"))


@contextlib.contextmanager
def _quiet_c_stdout():
    """Silence C++ qpOASES/QRQP license banners written directly to file descriptor 1."""

    try:
        saved_fd = os.dup(1)
    except OSError:
        yield
        return
    try:
        with open(os.devnull, "w", encoding="utf-8") as sink:
            os.dup2(sink.fileno(), 1)
        yield
    finally:
        try:
            os.dup2(saved_fd, 1)
        finally:
            os.close(saved_fd)


def fatrop_plugin_available() -> bool:
    try:
        import casadi as ca

        return bool(ca.has_nlpsol("fatrop"))
    except Exception:
        return False


def sqp_qpsol_name() -> str:
    """Prefer qrqp, then osqp, then the qpOASES solver shipped inside CasADi.

    Missing plugins are skipped. Constructing an absent QP plugin can abort
    the process, so this only trusts ``has_qpsol`` or an explicit override.
    """

    override = os.environ.get("MPC_RT_QPSOL", "").strip()
    if override:
        return override
    try:
        import casadi as ca

        query = getattr(ca, "has_qpsol", None)
        if query is not None:
            for name in ("qrqp", "osqp", "qpoases"):
                if bool(query(name)):
                    return name
    except Exception:
        pass
    return "qpoases"


def _step(flow, state, control, n_disturbance: int):
    """Evaluate a discrete map that takes two or three arguments."""

    import casadi as ca

    if hasattr(flow, "n_in") and int(flow.n_in()) >= 3:
        width = max(int(n_disturbance), 1)
        if hasattr(flow, "size_in"):
            width = max(1, int(np.prod(flow.size_in(2))))
        return flow(state, control, ca.DM.zeros(width))
    return flow(state, control)


def _position_dim(model) -> int:
    if type(model).__name__ == "QuadrotorOuterModel":
        return 3
    return 2


def _halfspace_count(dim: int) -> int:
    return 6 if dim == 3 else 4


@dataclass
class RealTimeResult:
    success: bool
    status: str
    u0: np.ndarray
    state_prediction: np.ndarray | None
    solve_time_ms: float
    backend: str
    codegen: bool
    max_slack: float = 0.0
    control_horizon: np.ndarray | None = None


class RealTimeSolver:
    """One compiled corridor NMPC, reused across control ticks."""

    def __init__(
        self,
        model,
        *,
        horizon: int | None = None,
        backend: str = "ipopt",
        codegen: bool = False,
        sqp_iterations: int = 6,
        cache_dir: Path | None = None,
        stage_weight=None,
        input_weight=None,
        slew_weight=None,
        terminal_weight=None,
        cross_weight=None,
        output_rate_weight=None,
        pv_lin_x=None,
        pv_lin_u=None,
        pv_lin_xf=None,
        n_half: int | None = None,
        allow_ipopt_fallback: bool = True,
    ) -> None:
        if backend not in ("ipopt", "sqp_rti", "fatrop"):
            raise ValueError(f"unknown solver_backend {backend}")
        self.model = model
        self.horizon = int(model.horizon if horizon is None else horizon)
        self.backend = backend
        self.codegen = bool(codegen)
        self.sqp_iterations = max(1, min(8, int(sqp_iterations)))
        self.cache_dir = Path(cache_dir) if cache_dir is not None else CACHE_DIR
        self.nx = int(model.n_state)
        self.nu = int(model.n_input)
        self.nd = int(model.n_disturbance)
        self.dim = _position_dim(model)
        self.n_half = _halfspace_count(self.dim) if n_half is None else max(1, int(n_half))
        self.allow_ipopt_fallback = bool(allow_ipopt_fallback)
        self._Q, self._R, self._Rd, self._Qf = self._resolve_weights(
            stage_weight, input_weight, slew_weight, terminal_weight
        )
        self._N = (
            np.zeros((self.nx, self.nu), dtype=float)
            if cross_weight is None
            else np.asarray(cross_weight, dtype=float).reshape(self.nx, self.nu)
        )
        raw_c = getattr(model, "output_matrix", None)
        self._output_map = (
            np.eye(self.nx, dtype=float)
            if raw_c is None
            else np.asarray(raw_c, dtype=float).reshape(-1, self.nx)
        )
        ny = int(self._output_map.shape[0])
        self._output_rate_w = (
            np.zeros(ny, dtype=float)
            if output_rate_weight is None
            else np.asarray(output_rate_weight, dtype=float).reshape(ny)
        )
        self._pv_lin_x = (
            np.zeros(self.nx, dtype=float)
            if pv_lin_x is None
            else np.asarray(pv_lin_x, dtype=float).reshape(self.nx)
        )
        self._pv_lin_u = (
            np.zeros(self.nu, dtype=float)
            if pv_lin_u is None
            else np.asarray(pv_lin_u, dtype=float).reshape(self.nu)
        )
        self._pv_lin_xf = (
            np.zeros(self.nx, dtype=float)
            if pv_lin_xf is None
            else np.asarray(pv_lin_xf, dtype=float).reshape(self.nx)
        )
        self.backend_used = backend
        self.fallback = ""
        self.fallback_count = 0
        self._last = None
        self._build()

    @classmethod
    def _resolve_weights_for(cls, nx: int, nu: int, dim: int, stage_weight, input_weight, slew_weight, terminal_weight):
        if stage_weight is None:
            q = np.eye(nx, dtype=float)
            q[0, 0] = 18.0
            if nx > 1:
                q[1, 1] = 18.0
            if dim == 3 and nx > 2:
                q[2, 2] = 12.0
            elif nx > 2:
                q[2, 2] = 8.0
        else:
            q = np.asarray(stage_weight, dtype=float).reshape(nx, nx)
        r = (
            np.eye(nu, dtype=float) * 0.15
            if input_weight is None
            else np.asarray(input_weight, dtype=float).reshape(nu, nu)
        )
        rd = (
            np.eye(nu, dtype=float) * 0.35
            if slew_weight is None
            else np.asarray(slew_weight, dtype=float).reshape(nu, nu)
        )
        qf = (
            4.0 * q
            if terminal_weight is None
            else np.asarray(terminal_weight, dtype=float).reshape(nx, nx)
        )
        return q, r, rd, qf

    def _resolve_weights(self, stage_weight, input_weight, slew_weight, terminal_weight):
        return self._resolve_weights_for(
            self.nx, self.nu, self.dim, stage_weight, input_weight, slew_weight, terminal_weight
        )

    @staticmethod
    def _model_param_items_for(model) -> list[str]:
        if hasattr(model, "model_parameters"):
            try:
                params = model.model_parameters()
                return [f"{k}={float(v):.9g}" for k, v in sorted(params.items())]
            except Exception:
                pass
        items = []
        for attr in (
            "dt", "wheelbase", "understeer_gradient", "tau_v", "tau_delta",
            "slip", "gravity", "drag", "attitude_tau_s",
            "mass", "added_surge", "added_sway", "inertia", "added_yaw",
            "drag_surge", "drag_sway", "drag_yaw", "speed_floor_smoothing",
            "cable_length", "cart_mass", "load_mass", "damping",
            "viscous_friction", "coulomb_friction", "bias_force", "v_eps",
        ):
            if hasattr(model, attr):
                val = getattr(model, attr)
                if isinstance(val, (int, float, np.floating)):
                    items.append(f"{attr}={float(val):.9g}")
        return items

    def _model_param_items(self) -> list[str]:
        return self._model_param_items_for(self.model)

    @classmethod
    def signature_for(
        cls,
        model,
        horizon: int | None = None,
        *,
        n_half: int | None = None,
        stage_weight=None,
        input_weight=None,
        slew_weight=None,
        terminal_weight=None,
        cross_weight=None,
        output_rate_weight=None,
        pv_lin_x=None,
        pv_lin_u=None,
        pv_lin_xf=None,
    ) -> str:
        nx = int(model.n_state)
        nu = int(model.n_input)
        nd = int(model.n_disturbance)
        dim = _position_dim(model)
        nh = _halfspace_count(dim) if n_half is None else max(1, int(n_half))
        h = int(model.horizon if horizon is None else horizon)
        q, r, rd, qf = cls._resolve_weights_for(
            nx, nu, dim, stage_weight, input_weight, slew_weight, terminal_weight
        )
        raw_c = getattr(model, "output_matrix", None)
        ny = nx if raw_c is None else int(np.asarray(raw_c, dtype=float).shape[0])
        nc = np.zeros((nx, nu), dtype=float) if cross_weight is None else np.asarray(cross_weight, dtype=float).reshape(nx, nu)
        rw = np.zeros(ny, dtype=float) if output_rate_weight is None else np.asarray(output_rate_weight, dtype=float).reshape(ny)
        lx = np.zeros(nx, dtype=float) if pv_lin_x is None else np.asarray(pv_lin_x, dtype=float).reshape(nx)
        lu = np.zeros(nu, dtype=float) if pv_lin_u is None else np.asarray(pv_lin_u, dtype=float).reshape(nu)
        lxf = np.zeros(nx, dtype=float) if pv_lin_xf is None else np.asarray(pv_lin_xf, dtype=float).reshape(nx)
        bounds = model.bounds
        blob = "|".join(
            [
                "rt_v3",
                type(model).__name__,
                ",".join(cls._model_param_items_for(model)),
                str(h),
                str(nx),
                str(nu),
                str(nd),
                str(dim),
                str(nh),
                np.asarray(bounds.state_min, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.state_max, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.input_min, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.input_max, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.slew_min, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.slew_max, dtype=float).round(6).tobytes().hex(),
                q.round(6).tobytes().hex(),
                r.round(6).tobytes().hex(),
                rd.round(6).tobytes().hex(),
                qf.round(6).tobytes().hex(),
                nc.round(6).tobytes().hex(),
                rw.round(6).tobytes().hex(),
                lx.round(6).tobytes().hex(),
                lu.round(6).tobytes().hex(),
                lxf.round(6).tobytes().hex(),
                f"{float(model.dt):.9g}",
            ]
        )
        return hashlib.sha256(blob.encode()).hexdigest()[:16]

    def _signature(self) -> str:
        return self.signature_for(
            self.model,
            self.horizon,
            n_half=self.n_half,
            stage_weight=self._Q,
            input_weight=self._R,
            slew_weight=self._Rd,
            terminal_weight=self._Qf,
            cross_weight=self._N,
            output_rate_weight=self._output_rate_w,
            pv_lin_x=self._pv_lin_x,
            pv_lin_u=self._pv_lin_u,
            pv_lin_xf=self._pv_lin_xf,
        )

    def _state_box(self) -> tuple[np.ndarray, np.ndarray]:
        bounds = self.model.bounds
        lo = np.clip(np.asarray(bounds.state_min, dtype=float).reshape(self.nx), -1.0e3, 1.0e3)
        hi = np.clip(np.asarray(bounds.state_max, dtype=float).reshape(self.nx), -1.0e3, 1.0e3)
        hi = np.maximum(hi, lo + 1.0e-6)
        return lo, hi

    def update_input_bounds(self, u_min, u_max) -> None:
        lo = np.asarray(u_min, dtype=float).reshape(self.nu)
        hi = np.asarray(u_max, dtype=float).reshape(self.nu)
        self.model.bounds.input_min = lo.copy()
        self.model.bounds.input_max = hi.copy()
        start = self._state_count
        end = start + self._input_count
        self._lower_x[start:end] = np.tile(lo, self.horizon)
        self._upper_x[start:end] = np.tile(hi, self.horizon)
        if self._stage is not None:
            cursor = 0
            for _stage in range(self.horizon):
                cursor += self.nx
                self._stage_lower[cursor : cursor + self.nu] = lo
                self._stage_upper[cursor : cursor + self.nu] = hi
                cursor += self.nu + self.n_half

    def _build(self) -> None:
        import casadi as ca

        model = self.model
        nx, nu, nd, N = self.nx, self.nu, self.nd, self.horizon
        n_half = self.n_half
        flow = model.f_disc()
        states = ca.SX.sym("X", nx, N + 1)
        inputs = ca.SX.sym("U", nu, N)
        slacks = ca.SX.sym("S", n_half, N + 1)
        measured = ca.SX.sym("x0", nx)
        ref_traj = ca.SX.sym("Xref", nx, N + 1)
        u_ref_traj = ca.SX.sym("Uref", nu, N)
        previous = ca.SX.sym("uprev", nu)
        state_bias = ca.SX.sym("bias", nx)
        matrix_a = ca.SX.sym("A", n_half * self.dim, N + 1)
        vector_b = ca.SX.sym("b", n_half, N + 1)
        bounds = model.bounds
        stage = self._Q
        control = self._R
        slew = self._Rd
        terminal_w = self._Qf
        cross = self._N
        has_cross = bool(np.any(cross != 0.0))
        has_lin_x = bool(np.any(self._pv_lin_x != 0.0))
        has_lin_u = bool(np.any(self._pv_lin_u != 0.0))
        has_lin_xf = bool(np.any(self._pv_lin_xf != 0.0))
        has_rate = bool(np.any(self._output_rate_w > 0.0))
        c_dm = ca.DM(self._output_map)
        rw_dm = ca.DM(self._output_rate_w)
        dynamics = [states[:, 0] - measured]
        corridors = []
        slew_rows = []
        cost = 0
        for stage_index in range(N):
            successor = _step(flow, states[:, stage_index], inputs[:, stage_index], nd) + state_bias
            dynamics.append(states[:, stage_index + 1] - successor)
            delta = inputs[:, 0] - previous if stage_index == 0 else inputs[:, stage_index] - inputs[:, stage_index - 1]
            slew_rows.append(delta)
            error = states[:, stage_index] - ref_traj[:, stage_index]
            u_err = inputs[:, stage_index] - u_ref_traj[:, stage_index]
            cost = cost + ca.dot(error, ca.DM(stage) @ error)
            cost = cost + ca.dot(u_err, ca.DM(control) @ u_err)
            if has_cross:
                cost = cost + 2.0 * ca.dot(error, ca.DM(cross) @ u_err)
            if has_lin_x:
                cost = cost + ca.dot(ca.DM(self._pv_lin_x), error)
            if has_lin_u:
                cost = cost + ca.dot(ca.DM(self._pv_lin_u), u_err)
            if has_rate:
                y_rate = ca.mtimes(c_dm, successor - states[:, stage_index]) / float(model.dt)
                cost = cost + ca.dot(y_rate, rw_dm * y_rate)
            cost = cost + ca.dot(delta, ca.DM(slew) @ delta)
            position = states[: self.dim, stage_index]
            a_stage = ca.reshape(matrix_a[:, stage_index], n_half, self.dim)
            corridors.append(ca.mtimes(a_stage, position) - vector_b[:, stage_index] - slacks[:, stage_index])
            cost = cost + 400.0 * ca.sum1(slacks[:, stage_index]) + 40.0 * ca.sumsqr(slacks[:, stage_index])
        terminal = states[:, N] - ref_traj[:, N]
        cost = cost + ca.dot(terminal, ca.DM(terminal_w) @ terminal)
        if has_lin_xf:
            cost = cost + ca.dot(ca.DM(self._pv_lin_xf), terminal)
        position_n = states[: self.dim, N]
        a_last = ca.reshape(matrix_a[:, N], n_half, self.dim)
        corridors.append(ca.mtimes(a_last, position_n) - vector_b[:, N] - slacks[:, N])
        cost = cost + 400.0 * ca.sum1(slacks[:, N]) + 40.0 * ca.sumsqr(slacks[:, N])
        defects = dynamics + corridors + slew_rows
        decision = ca.vertcat(ca.vec(states), ca.vec(inputs), ca.vec(slacks))
        parameter = ca.vertcat(
            measured,
            ca.vec(ref_traj),
            ca.vec(u_ref_traj),
            previous,
            state_bias,
            ca.vec(matrix_a),
            ca.vec(vector_b),
        )
        self._nlp = {"x": decision, "f": cost, "g": ca.vertcat(*defects), "p": parameter}
        self._n_eq = (N + 1) * nx
        self._n_corr = (N + 1) * n_half
        self._n_slew = N * nu
        slew_lo = np.tile(np.asarray(bounds.slew_min, dtype=float).reshape(nu), N)
        slew_hi = np.tile(np.asarray(bounds.slew_max, dtype=float).reshape(nu), N)
        self._lower_g = np.concatenate(
            [np.zeros(self._n_eq), np.full(self._n_corr, -np.inf), slew_lo]
        )
        self._upper_g = np.concatenate(
            [np.zeros(self._n_eq), np.zeros(self._n_corr), slew_hi]
        )
        x_lo, x_hi = self._state_box()
        self._lower_x = np.concatenate(
            [
                np.tile(x_lo, N + 1),
                np.tile(np.asarray(bounds.input_min, dtype=float).reshape(nu), N),
                np.zeros(n_half * (N + 1)),
            ]
        )
        self._upper_x = np.concatenate(
            [
                np.tile(x_hi, N + 1),
                np.tile(np.asarray(bounds.input_max, dtype=float).reshape(nu), N),
                np.full(n_half * (N + 1), 20.0),
            ]
        )
        self._state_count = nx * (N + 1)
        self._input_count = nu * N
        constraint = ca.vertcat(*defects)
        gradient = ca.gradient(cost, decision)
        jacobian = ca.jacobian(constraint, decision)
        hessian = ca.hessian(cost, decision)[0]
        oracle = ca.Function(
            "rt_oracle_" + self._signature(),
            [decision, parameter],
            [cost, constraint, gradient, jacobian, hessian],
            ["x", "p"],
            ["f", "g", "grad", "jac", "hess"],
        ).expand()
        self._oracle_sx = oracle
        self._oracle = oracle
        self._library = None
        self._ipopt = self._make("ipopt")
        self._sqp = None
        self._stage = None
        if self.backend == "sqp_rti":
            self._sqp = self._make("sqp_rti")
        elif self.backend == "fatrop":
            try:
                self._attach_fatrop()
            except Exception as exc:
                self.backend_used = "ipopt"
                self.fallback = str(exc).split("\n")[0][:180]

    def _attach_fatrop(self) -> None:
        """Stage-ordered OCP. CasADi's FATROP plugin reads each stage as ``[x_k, u_k]``.

        Corridor slacks ride in the control block, so a half-space row touches
        only that stage. Dynamics equalities are the ``x_{k+1} - (f(x_k, u_k) + bias)``
        rows the plugin factors with a Riccati recursion.
        """

        import casadi as ca

        if not fatrop_plugin_available():
            raise RuntimeError("fatrop plugin is not available")
        model = self.model
        nx, nu, nd, N = self.nx, self.nu, self.nd, self.horizon
        n_half = self.n_half
        flow = model.f_disc()
        bounds = model.bounds
        x_lo, x_hi = self._state_box()
        symbols: list = []
        lower: list[float] = []
        upper: list[float] = []

        def allocate(count: int, low, high):
            symbol = ca.SX.sym("w", count)
            symbols.append(symbol)
            lows = np.full(count, float(low)) if np.isscalar(low) else np.asarray(low, dtype=float)
            highs = np.full(count, float(high)) if np.isscalar(high) else np.asarray(high, dtype=float)
            lower.extend(float(value) for value in lows)
            upper.extend(float(value) for value in highs)
            return symbol

        states = []
        controls = []
        slacks = []
        for stage in range(N + 1):
            states.append(allocate(nx, x_lo, x_hi))
            if stage < N:
                controls.append(allocate(nu, bounds.input_min, bounds.input_max))
            slacks.append(allocate(n_half, 0.0, 20.0))
        decision = ca.vertcat(*symbols)
        measured = ca.SX.sym("x0", nx)
        ref_traj = ca.SX.sym("Xref", nx, N + 1)
        u_ref_traj = ca.SX.sym("Uref", nu, N)
        previous = ca.SX.sym("uprev", nu)
        state_bias = ca.SX.sym("bias", nx)
        matrix_a = ca.SX.sym("A", n_half * self.dim, N + 1)
        vector_b = ca.SX.sym("b", n_half, N + 1)
        parameter = ca.vertcat(
            measured,
            ca.vec(ref_traj),
            ca.vec(u_ref_traj),
            previous,
            state_bias,
            ca.vec(matrix_a),
            ca.vec(vector_b),
        )
        stage_weight = self._Q
        control_weight = self._R
        slew_weight = self._Rd
        terminal_weight = self._Qf
        cross_w = self._N
        has_cross = bool(np.any(cross_w != 0.0))
        has_lin_x = bool(np.any(self._pv_lin_x != 0.0))
        has_lin_u = bool(np.any(self._pv_lin_u != 0.0))
        has_lin_xf = bool(np.any(self._pv_lin_xf != 0.0))
        has_rate = bool(np.any(self._output_rate_w > 0.0))
        c_dm = ca.DM(self._output_map)
        rw_dm = ca.DM(self._output_rate_w)
        rows = []
        cost = 0
        for stage in range(N):
            successor = _step(flow, states[stage], controls[stage], nd) + state_bias
            rows.append(states[stage + 1] - successor)
            a_stage = ca.reshape(matrix_a[:, stage], n_half, self.dim)
            rows.append(ca.mtimes(a_stage, states[stage][: self.dim]) - vector_b[:, stage] - slacks[stage])
            error = states[stage] - ref_traj[:, stage]
            u_err = controls[stage] - u_ref_traj[:, stage]
            delta = controls[stage] - previous if stage == 0 else controls[stage] - controls[stage - 1]
            cost = cost + ca.dot(error, ca.DM(stage_weight) @ error)
            cost = cost + ca.dot(u_err, ca.DM(control_weight) @ u_err)
            if has_cross:
                cost = cost + 2.0 * ca.dot(error, ca.DM(cross_w) @ u_err)
            if has_lin_x:
                cost = cost + ca.dot(ca.DM(self._pv_lin_x), error)
            if has_lin_u:
                cost = cost + ca.dot(ca.DM(self._pv_lin_u), u_err)
            if has_rate:
                y_rate = ca.mtimes(c_dm, successor - states[stage]) / float(model.dt)
                cost = cost + ca.dot(y_rate, rw_dm * y_rate)
            cost = cost + ca.dot(delta, ca.DM(slew_weight) @ delta)
            cost = cost + 400.0 * ca.sum1(slacks[stage]) + 40.0 * ca.sumsqr(slacks[stage])
        a_last = ca.reshape(matrix_a[:, N], n_half, self.dim)
        rows.append(ca.mtimes(a_last, states[N][: self.dim]) - vector_b[:, N] - slacks[N])
        terminal = states[N] - ref_traj[:, N]
        cost = cost + ca.dot(terminal, ca.DM(terminal_weight) @ terminal)
        if has_lin_xf:
            cost = cost + ca.dot(ca.DM(self._pv_lin_xf), terminal)
        cost = cost + 400.0 * ca.sum1(slacks[N]) + 40.0 * ca.sumsqr(slacks[N])
        constraint = ca.vertcat(*rows)
        oracle = ca.Function(
            "rt_stage_" + self._signature(),
            [decision, parameter],
            [cost, constraint, ca.gradient(cost, decision), ca.jacobian(constraint, decision), ca.hessian(cost, decision)[0]],
            ["x", "p"],
            ["f", "g", "grad", "jac", "hess"],
        ).expand()
        if self.codegen:
            self._oracle = self._compile_oracle(oracle)
        compiled = {"jit": True, "compiler": "shell", "jit_options": {"flags": ["-O3"], "verbose": False}} if self.codegen else {}
        options = {
            "expand": not self.codegen,
            "structure_detection": "manual",
            "N": N,
            "nx": [nx] * (N + 1),
            "nu": [nu + n_half] * N + [n_half],
            "ng": [n_half] * (N + 1),
            "print_time": False,
            "error_on_fail": False,
            "fatrop": {"print_level": 0, "max_iter": 20, "tol": 1.0e-3},
        }
        options.update(compiled)
        self._stage = ca.nlpsol("rt_fatrop_" + self._signature(), "fatrop", {"x": decision, "f": cost, "g": constraint, "p": parameter}, options)
        self._stage_lower = np.asarray(lower, dtype=float)
        self._stage_upper = np.asarray(upper, dtype=float)
        self._stage_lbg = np.concatenate(
            [np.concatenate([np.zeros(nx), np.full(n_half, -np.inf)]) for _ in range(N)] + [np.full(n_half, -np.inf)]
        )
        self._stage_ubg = np.zeros(self._stage_lbg.shape[0])
        self._stage_last = None

    def _compile_oracle(self, oracle):
        import casadi as ca

        self.cache_dir.mkdir(parents=True, exist_ok=True)
        stem = "rt_oracle_" + self._signature()
        source = self.cache_dir / f"{stem}.c"
        library = self.cache_dir / f"{stem}.so"
        if not library.exists():
            here = Path.cwd()
            try:
                os.chdir(self.cache_dir)
                oracle.generate(source.name, {"with_header": True})
            finally:
                os.chdir(here)
            generated = self.cache_dir / source.name
            if not generated.exists():
                generated = here / source.name
            subprocess.check_call(
                ["gcc", "-O3", "-shared", "-fPIC", "-o", str(library), str(generated)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        importer = ca.Importer(str(library), "dll")
        self._library = library
        loaded = ca.external(oracle.name(), importer)
        probe_x = np.zeros(int(oracle.numel_in(0)))
        probe_p = np.zeros(int(oracle.numel_in(1)))
        loaded(probe_x, probe_p)
        return loaded

    def _load_or_compile_nlpsol(self, name: str, plugin: str, stem: str, options: dict, *, record_primary: bool = False):
        import casadi as ca

        sym_opts = dict(options)
        sym_opts["expand"] = True
        if not self.codegen:
            with _quiet_c_stdout():
                return ca.nlpsol(name, plugin, self._nlp, sym_opts)

        self.cache_dir.mkdir(parents=True, exist_ok=True)
        library = self.cache_dir / f"{stem}.so"
        run_opts = {k: v for k, v in options.items() if k != "expand"}
        if library.exists():
            try:
                with _quiet_c_stdout():
                    loaded = ca.nlpsol(name, plugin, str(library), run_opts)
                if record_primary or self._library is None:
                    self._library = library
                return loaded
            except Exception:
                pass

        with _quiet_c_stdout():
            proto = ca.nlpsol(name + "_proto", plugin, self._nlp, sym_opts)
        if shutil.which("gcc") is None:
            return proto

        with tempfile.TemporaryDirectory(dir=self.cache_dir, prefix=f".{stem}_") as tmp:
            tmp_path = Path(tmp)
            c_name = f"{stem}.c"
            here = Path.cwd()
            try:
                os.chdir(tmp_path)
                proto.generate_dependencies(c_name)
            finally:
                os.chdir(here)
            generated = tmp_path / c_name
            if not generated.exists():
                generated = here / c_name
            tmp_so = tmp_path / f"{stem}.so"
            subprocess.check_call(
                ["gcc", "-O3", "-shared", "-fPIC", "-o", str(tmp_so), str(generated)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            os.replace(tmp_so, library)

        if record_primary or self._library is None:
            self._library = library
        with _quiet_c_stdout():
            return ca.nlpsol(name, plugin, str(library), run_opts)

    def _make(self, backend: str):
        import casadi as ca

        problem = self._nlp
        sig = self._signature()
        if backend == "sqp_rti":
            qpsol = sqp_qpsol_name()
            quiet = {"print_time": False, "error_on_fail": False}
            if qpsol == "qpoases":
                quiet["printLevel"] = "none"
            elif qpsol == "qrqp":
                quiet["print_header"] = False
                quiet["print_iter"] = False
                quiet["print_info"] = False
            options = {
                "qpsol": qpsol,
                "qpsol_options": quiet,
                "max_iter": self.sqp_iterations,
                "hessian_approximation": "exact",
                "tol_pr": 1e-3,
                "tol_du": 1e-3,
                "convexify_strategy": "regularize",
                "print_iteration": False,
                "print_header": False,
                "print_status": False,
                "print_time": False,
                "error_on_fail": False,
            }
            return self._load_or_compile_nlpsol(
                "rt_sqp_" + sig,
                "sqpmethod",
                "rt_sqp_" + sig,
                options,
                record_primary=False,
            )
        if backend == "fatrop":
            if not fatrop_plugin_available():
                raise RuntimeError("fatrop plugin is not available")
            equality = [True] * self._n_eq + [False] * (len(self._lower_g) - self._n_eq)
            options = {
                "expand": True,
                "structure_detection": "auto",
                "equality": equality,
                "print_time": False,
                "error_on_fail": False,
                "fatrop": {"print_level": 0, "max_iter": 20, "tol": 1e-3},
            }
            return ca.nlpsol("rt_fatrop_" + sig, "fatrop", problem, options)
        options = {
            "print_time": False,
            "error_on_fail": False,
            "ipopt": {
                "print_level": 0,
                "sb": "yes",
                "max_iter": 25,
                "tol": 1e-4,
                "acceptable_tol": 1e-3,
                "warm_start_init_point": "yes",
            },
        }
        return self._load_or_compile_nlpsol(
            "rt_ipopt_" + sig,
            "ipopt",
            "rt_oracle_" + sig,
            options,
            record_primary=True,
        )

    def _default_halfspaces(self, reference: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        dim = self.dim
        matrix = np.vstack((np.eye(dim), -np.eye(dim)))
        center = np.asarray(reference[:dim], dtype=float)
        span = np.full(dim, 2.5)
        bound = np.concatenate((center + span, -center + span))
        return matrix, bound

    def _pack_halfspaces(self, corridors, ref_traj: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Pack per-stage halfspaces ``(n_half * dim, N + 1)`` and ``(n_half, N + 1)``.

        Accepts:
        - ``None`` / empty: wide inactive box around each stage reference
        - tuple ``(safe_A, safe_b)`` already shaped ``(n_rows * dim, H + 1)`` / ``(n_rows, H + 1)``
        - list of stage dicts ``[{"A": ..., "b": ...}, ...]`` (from ``stage_halfspaces``)
        """

        stages = self.horizon + 1
        packed_a = np.zeros((self.n_half * self.dim, stages), dtype=float)
        packed_b = np.full((self.n_half, stages), 1.0e3, dtype=float)
        if (
            isinstance(corridors, tuple)
            and len(corridors) == 2
            and corridors[0] is not None
            and corridors[1] is not None
        ):
            raw_a = np.asarray(corridors[0], dtype=float)
            raw_b = np.asarray(corridors[1], dtype=float)
            if raw_a.ndim == 2 and raw_b.ndim == 2 and raw_b.shape[0] > 0:
                in_rows = raw_b.shape[0]
                in_cols = max(1, raw_a.shape[0] // in_rows)
                copy_rows = min(self.n_half, in_rows)
                copy_cols = min(self.dim, in_cols)
                for st in range(stages):
                    src_st = min(st, raw_b.shape[1] - 1)
                    block_in = raw_a[:, src_st].reshape((in_rows, in_cols), order="F")
                    block_out = np.zeros((self.n_half, self.dim), dtype=float)
                    block_out[:copy_rows, :copy_cols] = block_in[:copy_rows, :copy_cols]
                    packed_a[:, st] = block_out.reshape(-1, order="F")
                    packed_b[:copy_rows, st] = raw_b[:copy_rows, src_st]
                return packed_a, packed_b
        if not corridors:
            for st in range(stages):
                mat, bnd = self._default_halfspaces(ref_traj[:, st])
                count = min(self.n_half, mat.shape[0])
                block = np.zeros((self.n_half, self.dim), dtype=float)
                block[:count, : self.dim] = mat[:count, : self.dim]
                packed_a[:, st] = block.reshape(-1, order="F")
                packed_b[:count, st] = bnd[:count]
            return packed_a, packed_b
        for st in range(stages):
            item = corridors[min(st, len(corridors) - 1)]
            rows = np.asarray(item["A"], dtype=float)
            rhs = np.asarray(item["b"], dtype=float).reshape(-1)
            count = min(self.n_half, rows.shape[0], rhs.shape[0])
            cols = min(self.dim, rows.shape[1]) if rows.ndim == 2 else 0
            block = np.zeros((self.n_half, self.dim), dtype=float)
            if count > 0 and cols > 0:
                block[:count, :cols] = rows[:count, :cols]
            packed_a[:, st] = block.reshape(-1, order="F")
            if count > 0:
                packed_b[:count, st] = rhs[:count]
        return packed_a, packed_b

    def _pack_references(self, reference, input_reference=None) -> tuple[np.ndarray, np.ndarray]:
        ref_arr = np.asarray(reference, dtype=float)
        if ref_arr.ndim == 1:
            ref_traj = np.tile(ref_arr.reshape(self.nx, 1), (1, self.horizon + 1))
        else:
            rows = ref_arr.reshape(-1, self.nx)
            if len(rows) >= self.horizon + 1:
                rows = rows[: self.horizon + 1]
            else:
                pad = np.repeat(rows[-1:], self.horizon + 1 - len(rows), axis=0)
                rows = np.vstack((rows, pad))
            ref_traj = rows.T.copy()
        if input_reference is None:
            u_ref_traj = np.zeros((self.nu, self.horizon), dtype=float)
        else:
            u_arr = np.asarray(input_reference, dtype=float)
            if u_arr.ndim == 1:
                u_ref_traj = np.tile(u_arr.reshape(self.nu, 1), (1, self.horizon))
            else:
                u_rows = u_arr.reshape(-1, self.nu)
                if len(u_rows) >= self.horizon:
                    u_rows = u_rows[: self.horizon]
                else:
                    pad = np.repeat(u_rows[-1:], self.horizon - len(u_rows), axis=0)
                    u_rows = np.vstack((u_rows, pad))
                u_ref_traj = u_rows.T.copy()
        return ref_traj, u_ref_traj

    def reset_warm_start(self) -> None:
        self._last = None
        if hasattr(self, "_stage_last"):
            self._stage_last = None

    def _shift(self, decision: np.ndarray, state0: np.ndarray) -> np.ndarray:
        states = decision[: self._state_count].reshape((self.nx, self.horizon + 1), order="F")
        inputs = decision[self._state_count : self._state_count + self._input_count].reshape((self.nu, self.horizon), order="F")
        slacks = decision[self._state_count + self._input_count :].reshape((self.n_half, self.horizon + 1), order="F")
        states = states.copy()
        inputs = inputs.copy()
        slacks = slacks.copy()
        states[:, :-1] = states[:, 1:]
        states[:, 0] = state0
        inputs[:, :-1] = inputs[:, 1:]
        slacks[:, :-1] = slacks[:, 1:]
        return np.concatenate(
            [
                np.asfortranarray(states).reshape(-1, order="F"),
                np.asfortranarray(inputs).reshape(-1, order="F"),
                np.asfortranarray(slacks).reshape(-1, order="F"),
            ]
        )

    def _guess(self, state0: np.ndarray, reference: np.ndarray, previous: np.ndarray) -> np.ndarray:
        if self._last is not None and self._last.shape[0] == self._lower_x.shape[0]:
            return self._shift(self._last, state0)
        states = np.zeros((self.nx, self.horizon + 1))
        inputs = np.zeros((self.nu, self.horizon))
        states[:, 0] = state0
        command = np.clip(np.asarray(previous, dtype=float), self.model.bounds.input_min, self.model.bounds.input_max)
        load = np.zeros(self.nd)
        for stage in range(self.horizon):
            inputs[:, stage] = command
            if self.nd:
                nxt = self.model.step(states[:, stage], command, load)
            else:
                nxt = self.model.step(states[:, stage], command, load)
            states[:, stage + 1] = np.asarray(nxt, dtype=float).reshape(self.nx)
        return np.concatenate(
            [
                np.asfortranarray(states).reshape(-1, order="F"),
                np.asfortranarray(inputs).reshape(-1, order="F"),
                np.zeros(self.n_half * (self.horizon + 1)),
            ]
        )

    def _call(self, solver, guess, parameter) -> tuple[np.ndarray | None, str, bool]:
        try:
            solved = solver(
                x0=guess,
                lbx=self._lower_x,
                ubx=self._upper_x,
                lbg=self._lower_g,
                ubg=self._upper_g,
                p=parameter,
            )
        except Exception as exc:
            return None, type(exc).__name__, False
        stats = {}
        try:
            stats = solver.stats()
        except Exception:
            stats = {}
        status = str(stats.get("return_status") or "")
        bad_tokens = ("Infeasible", "Invalid", "Error", "Failed", "NaN", "Restoration_Failed")
        has_bad = any(tok.lower() in status.lower() for tok in bad_tokens)
        success = (not has_bad) and (
            bool(stats.get("success"))
            or ("Succeed" in status)
            or ("Acceptable" in status)
            or status in {"0", "1"}
        )
        decision = np.asarray(solved["x"], dtype=float).reshape(-1)
        if not np.all(np.isfinite(decision)):
            return None, status or "nonfinite", False
        g_val = np.asarray(solved.get("g", []), dtype=float).reshape(-1)
        if g_val.size >= self._n_eq and not np.all(np.isfinite(g_val[: self._n_eq])):
            return None, status or "nonfinite_eq", False
        eq_viol = float(np.max(np.abs(g_val[: self._n_eq]))) if g_val.size >= self._n_eq else 0.0
        if has_bad or eq_viol > 5.0e-2:
            return None, status or f"eq_violation_{eq_viol:.3f}", False
        return decision, status or "ok", success

    def solve(
        self,
        state0,
        reference,
        u_prev=None,
        corridors=None,
        *,
        state_bias=None,
        input_reference=None,
    ) -> RealTimeResult:
        state0 = np.asarray(state0, dtype=float).reshape(self.nx)
        bounds = self.model.bounds
        if u_prev is None:
            previous = np.zeros(self.nu, dtype=float)
        else:
            previous = np.asarray(u_prev, dtype=float).reshape(self.nu)
        previous = np.clip(previous, bounds.input_min, bounds.input_max)
        if state_bias is None:
            bias = np.zeros(self.nx, dtype=float)
        else:
            bias = np.asarray(state_bias, dtype=float).reshape(self.nx)
            if not np.all(np.isfinite(bias)):
                bias = np.zeros(self.nx, dtype=float)
        ref_traj, u_ref_traj = self._pack_references(reference, input_reference)
        if self.backend == "fatrop" and self._stage is not None:
            return self._solve_stage(state0, ref_traj, u_ref_traj, previous, corridors, bias)
        matrix, bound = self._pack_halfspaces(corridors, ref_traj)
        parameter = np.concatenate(
            [
                state0,
                np.asfortranarray(ref_traj).reshape(-1, order="F"),
                np.asfortranarray(u_ref_traj).reshape(-1, order="F"),
                previous,
                bias,
                np.asfortranarray(matrix).reshape(-1, order="F"),
                np.asfortranarray(bound).reshape(-1, order="F"),
            ]
        )
        guess = self._guess(state0, ref_traj[:, -1], previous)
        started = time.perf_counter()
        solver = self._ipopt
        used = "ipopt"
        if self.backend == "sqp_rti" and self._sqp is not None:
            solver = self._sqp
            used = "sqp_rti"
        decision, status, success = self._call(solver, guess, parameter)
        if used == "sqp_rti" and decision is not None:
            success = True
        if decision is None and used != "ipopt":
            self.reset_warm_start()
            self.fallback = status
            self.fallback_count += 1
            if self.allow_ipopt_fallback:
                cold_guess = self._guess(state0, ref_traj[:, -1], previous)
                decision, status, success = self._call(self._ipopt, cold_guess, parameter)
                used = "ipopt"
        elapsed = (time.perf_counter() - started) * 1.0e3
        if decision is None:
            self.reset_warm_start()
            command = np.clip(previous, bounds.input_min, bounds.input_max)
            return RealTimeResult(False, status, command, None, elapsed, used, self.codegen, 0.0, None)
        self._last = decision
        command = decision[self._state_count : self._state_count + self.nu].copy()
        command = np.clip(command, bounds.input_min, bounds.input_max)
        command = np.clip(command, previous + bounds.slew_min, previous + bounds.slew_max)
        command = np.clip(command, bounds.input_min, bounds.input_max)
        prediction = decision[: self._state_count].reshape((self.nx, self.horizon + 1), order="F").T
        control_horizon = decision[self._state_count : self._state_count + self._input_count].reshape((self.nu, self.horizon), order="F").T.copy()
        return RealTimeResult(success, status, command, prediction, elapsed, used, self.codegen, self._stacked_slack(decision), control_horizon)

    def _stage_guess(self, state0: np.ndarray, previous: np.ndarray) -> np.ndarray:
        if self._stage_last is not None and self._stage_last.shape[0] == self._stage_lower.shape[0]:
            return self._stage_last.copy()
        command = np.clip(previous, self.model.bounds.input_min, self.model.bounds.input_max)
        state = np.array(state0, copy=True)
        pieces = []
        load = np.zeros(self.nd)
        for stage in range(self.horizon):
            pieces.append(state)
            pieces.append(command)
            pieces.append(np.zeros(self.n_half))
            state = np.asarray(self.model.step(state, command, load), dtype=float).reshape(self.nx)
        pieces.append(state)
        pieces.append(np.zeros(self.n_half))
        return np.concatenate(pieces)

    def _solve_stage(self, state0, ref_traj, u_ref_traj, previous, corridors, bias) -> RealTimeResult:
        matrix, bound = self._pack_halfspaces(corridors, ref_traj)
        parameter = np.concatenate(
            [
                state0,
                np.asfortranarray(ref_traj).reshape(-1, order="F"),
                np.asfortranarray(u_ref_traj).reshape(-1, order="F"),
                previous,
                bias,
                np.asfortranarray(matrix).reshape(-1, order="F"),
                np.asfortranarray(bound).reshape(-1, order="F"),
            ]
        )
        bounds = self.model.bounds
        lower = self._stage_lower.copy()
        upper = self._stage_upper.copy()
        lower[: self.nx] = state0
        upper[: self.nx] = state0
        # Enforce stage-0 slew bounds directly in FATROP box bounds.
        u0_lo = np.maximum(bounds.input_min, previous + bounds.slew_min)
        u0_hi = np.minimum(bounds.input_max, previous + bounds.slew_max)
        u0_hi = np.maximum(u0_hi, u0_lo)
        lower[self.nx : self.nx + self.nu] = u0_lo
        upper[self.nx : self.nx + self.nu] = u0_hi
        guess = self._stage_guess(state0, previous)
        started = time.perf_counter()
        decision, status, success = self._call_stage(self._stage, guess, parameter, lower, upper)
        used = "fatrop"
        if decision is None:
            self._stage_last = None
            self.fallback_count += 1
            self.fallback = status
            if not self.allow_ipopt_fallback:
                elapsed = (time.perf_counter() - started) * 1.0e3
                command = np.clip(previous, bounds.input_min, bounds.input_max)
                return RealTimeResult(False, status, command, None, elapsed, used, self.codegen, 0.0, None)
            stacked = self._solve_stacked(state0, ref_traj.T, previous, corridors, state_bias=bias, input_reference=u_ref_traj.T)
            stacked.solve_time_ms += (time.perf_counter() - started) * 1.0e3
            stacked.backend = "ipopt"
            return stacked
        elapsed = (time.perf_counter() - started) * 1.0e3
        self._stage_last = decision
        command = decision[self.nx : self.nx + self.nu].copy()
        command = np.clip(command, bounds.input_min, bounds.input_max)
        command = np.clip(command, previous + bounds.slew_min, previous + bounds.slew_max)
        command = np.clip(command, bounds.input_min, bounds.input_max)
        prediction = self._stage_states(decision)
        control_horizon = self._stage_controls(decision)
        return RealTimeResult(
            success, status or "ok", command, prediction, elapsed, used, self.codegen, self._stage_slack(decision), control_horizon
        )

    def _call_stage(self, solver, guess, parameter, lower, upper):
        try:
            solved = solver(
                x0=guess,
                lbx=lower,
                ubx=upper,
                lbg=self._stage_lbg,
                ubg=self._stage_ubg,
                p=parameter,
            )
        except Exception as exc:
            return None, type(exc).__name__, False
        stats = {}
        try:
            stats = solver.stats()
        except Exception:
            stats = {}
        status = str(stats.get("return_status") or "")
        success = bool(stats.get("success")) or status in {"0", "1"} or ("Succeed" in status)
        decision = np.asarray(solved["x"], dtype=float).reshape(-1)
        if not np.all(np.isfinite(decision)):
            return None, status or "nonfinite", False
        return decision, status or "ok", success

    def _stage_states(self, decision: np.ndarray) -> np.ndarray:
        rows = np.zeros((self.horizon + 1, self.nx))
        cursor = 0
        for stage in range(self.horizon + 1):
            rows[stage] = decision[cursor : cursor + self.nx]
            cursor += self.nx
            if stage < self.horizon:
                cursor += self.nu
            cursor += self.n_half
        return rows

    def _stage_controls(self, decision: np.ndarray) -> np.ndarray:
        rows = np.zeros((self.horizon, self.nu))
        cursor = 0
        for stage in range(self.horizon):
            cursor += self.nx
            rows[stage] = decision[cursor : cursor + self.nu]
            cursor += self.nu + self.n_half
        return rows

    def _stacked_slack(self, decision: np.ndarray) -> float:
        tail = np.asarray(decision[self._state_count + self._input_count :], dtype=float)
        finite = tail[np.isfinite(tail)]
        if finite.size == 0:
            return 0.0
        return float(np.max(finite))

    def _stage_slack(self, decision: np.ndarray) -> float:
        values = []
        cursor = 0
        for stage in range(self.horizon + 1):
            cursor += self.nx
            if stage < self.horizon:
                cursor += self.nu
            block = np.asarray(decision[cursor : cursor + self.n_half], dtype=float)
            if block.size:
                values.append(block)
            cursor += self.n_half
        if not values:
            return 0.0
        finite = np.concatenate(values)
        finite = finite[np.isfinite(finite)]
        if finite.size == 0:
            return 0.0
        return float(np.max(finite))

    def _solve_stacked(self, state0, reference, previous, corridors, *, state_bias=None, input_reference=None) -> RealTimeResult:
        saved = self.backend
        self.backend = "ipopt"
        try:
            return self.solve(
                state0,
                reference,
                previous,
                corridors,
                state_bias=state_bias,
                input_reference=input_reference,
            )
        finally:
            self.backend = saved

    @property
    def library_path(self) -> Path | None:
        return self._library
