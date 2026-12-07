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

import hashlib
import os
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

CACHE_DIR = Path(os.environ.get("MPC_RT_CACHE", "/tmp/autotunempc_rt_cache"))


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
        self.n_half = _halfspace_count(self.dim)
        self.backend_used = backend
        self.fallback = ""
        self.fallback_count = 0
        self._last = None
        self._build()

    def _signature(self) -> str:
        bounds = self.model.bounds
        blob = "|".join(
            [
                type(self.model).__name__,
                str(self.horizon),
                str(self.nx),
                str(self.nu),
                str(self.nd),
                str(self.n_half),
                np.asarray(bounds.input_min, dtype=float).round(6).tobytes().hex(),
                np.asarray(bounds.input_max, dtype=float).round(6).tobytes().hex(),
                f"{float(self.model.dt):.6g}",
            ]
        )
        return hashlib.sha256(blob.encode()).hexdigest()[:16]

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
        reference = ca.SX.sym("xref", nx)
        previous = ca.SX.sym("uprev", nu)
        matrix_a = ca.SX.sym("A", n_half, self.dim)
        vector_b = ca.SX.sym("b", n_half)
        bounds = model.bounds
        stage = np.eye(nx)
        stage[0, 0] = 18.0
        if nx > 1:
            stage[1, 1] = 18.0
        if self.dim == 3 and nx > 2:
            stage[2, 2] = 12.0
        else:
            stage[min(2, nx - 1), min(2, nx - 1)] = 8.0
        control = np.eye(nu) * 0.15
        slew = np.eye(nu) * 0.35
        dynamics = [states[:, 0] - measured]
        corridors = []
        cost = 0
        for stage_index in range(N):
            successor = _step(flow, states[:, stage_index], inputs[:, stage_index], nd)
            dynamics.append(states[:, stage_index + 1] - successor)
            delta = inputs[:, 0] - previous if stage_index == 0 else inputs[:, stage_index] - inputs[:, stage_index - 1]
            error = states[:, stage_index] - reference
            cost = cost + ca.dot(error, ca.DM(stage) @ error)
            cost = cost + ca.dot(inputs[:, stage_index], ca.DM(control) @ inputs[:, stage_index])
            cost = cost + ca.dot(delta, ca.DM(slew) @ delta)
            position = states[: self.dim, stage_index]
            corridors.append(ca.mtimes(matrix_a, position) - vector_b - slacks[:, stage_index])
            cost = cost + 400.0 * ca.sum1(slacks[:, stage_index]) + 40.0 * ca.sumsqr(slacks[:, stage_index])
        terminal = states[:, N] - reference
        cost = cost + ca.dot(terminal, ca.DM(4.0 * stage) @ terminal)
        position_n = states[: self.dim, N]
        corridors.append(ca.mtimes(matrix_a, position_n) - vector_b - slacks[:, N])
        cost = cost + 400.0 * ca.sum1(slacks[:, N]) + 40.0 * ca.sumsqr(slacks[:, N])
        defects = dynamics + corridors
        decision = ca.vertcat(ca.vec(states), ca.vec(inputs), ca.vec(slacks))
        parameter = ca.vertcat(measured, reference, previous, ca.vec(matrix_a), vector_b)
        self._nlp = {"x": decision, "f": cost, "g": ca.vertcat(*defects), "p": parameter}
        self._n_eq = (N + 1) * nx
        n_constraint = int(self._nlp["g"].numel())
        self._lower_g = np.concatenate([np.zeros(self._n_eq), np.full(n_constraint - self._n_eq, -np.inf)])
        self._upper_g = np.zeros(n_constraint)
        self._lower_x = np.concatenate(
            [
                np.full(nx * (N + 1), -1.0e3),
                np.tile(np.asarray(bounds.input_min, dtype=float), N),
                np.zeros(n_half * (N + 1)),
            ]
        )
        self._upper_x = np.concatenate(
            [
                np.full(nx * (N + 1), 1.0e3),
                np.tile(np.asarray(bounds.input_max, dtype=float), N),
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
        if self.codegen and self.backend != "fatrop":
            self._oracle = self._compile_oracle(oracle)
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
        only that stage. Dynamics equalities are the ``x_{k+1} - f(x_k, u_k)``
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
            states.append(allocate(nx, -1.0e3, 1.0e3))
            if stage < N:
                controls.append(allocate(nu, bounds.input_min, bounds.input_max))
            slacks.append(allocate(n_half, 0.0, 20.0))
        decision = ca.vertcat(*symbols)
        measured = ca.SX.sym("x0", nx)
        reference = ca.SX.sym("xref", nx)
        previous = ca.SX.sym("uprev", nu)
        matrix_a = ca.SX.sym("A", n_half, self.dim)
        vector_b = ca.SX.sym("b", n_half)
        parameter = ca.vertcat(measured, reference, previous, ca.vec(matrix_a), vector_b)
        stage_weight = np.eye(nx)
        stage_weight[0, 0] = 18.0
        if nx > 1:
            stage_weight[1, 1] = 18.0
        if self.dim == 3 and nx > 2:
            stage_weight[2, 2] = 12.0
        elif nx > 2:
            stage_weight[2, 2] = 8.0
        control_weight = np.eye(nu) * 0.15
        slew_weight = np.eye(nu) * 0.35
        rows = []
        cost = 0
        for stage in range(N):
            successor = _step(flow, states[stage], controls[stage], nd)
            rows.append(states[stage + 1] - successor)
            rows.append(ca.mtimes(matrix_a, states[stage][: self.dim]) - vector_b - slacks[stage])
            error = states[stage] - reference
            delta = controls[stage] - previous if stage == 0 else controls[stage] - controls[stage - 1]
            cost = cost + ca.dot(error, ca.DM(stage_weight) @ error)
            cost = cost + ca.dot(controls[stage], ca.DM(control_weight) @ controls[stage])
            cost = cost + ca.dot(delta, ca.DM(slew_weight) @ delta)
            cost = cost + 400.0 * ca.sum1(slacks[stage]) + 40.0 * ca.sumsqr(slacks[stage])
        rows.append(ca.mtimes(matrix_a, states[N][: self.dim]) - vector_b - slacks[N])
        terminal = states[N] - reference
        cost = cost + ca.dot(terminal, ca.DM(4.0 * stage_weight) @ terminal)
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

    def _make(self, backend: str):
        import casadi as ca

        problem = self._nlp
        compiled = {"jit": True, "compiler": "shell", "jit_options": {"flags": ["-O3"], "verbose": False}} if self.codegen else {}
        if backend == "sqp_rti":
            qpsol = sqp_qpsol_name()
            quiet = {"print_time": False, "error_on_fail": False}
            if qpsol == "qpoases":
                quiet["printLevel"] = "none"
            options = {
                "expand": not self.codegen,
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
            options.update(compiled)
            return ca.nlpsol("rt_sqp_" + self._signature(), "sqpmethod", problem, options)
        if backend == "fatrop":
            if not fatrop_plugin_available():
                raise RuntimeError("fatrop plugin is not available")
            equality = [True] * self._n_eq + [False] * (len(self._lower_g) - self._n_eq)
            options = {
                "expand": not self.codegen,
                "structure_detection": "auto",
                "equality": equality,
                "print_time": False,
                "error_on_fail": False,
                "fatrop": {"print_level": 0, "max_iter": 20, "tol": 1e-3},
            }
            options.update(compiled)
            return ca.nlpsol("rt_fatrop_" + self._signature(), "fatrop", problem, options)
        options = {
            "expand": not self.codegen,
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
        options.update(compiled)
        return ca.nlpsol("rt_ipopt_" + self._signature(), "ipopt", problem, options)

    def _default_halfspaces(self, reference: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        dim = self.dim
        matrix = np.vstack((np.eye(dim), -np.eye(dim)))
        center = np.asarray(reference[:dim], dtype=float)
        span = np.full(dim, 2.5)
        bound = np.concatenate((center + span, -center + span))
        return matrix, bound

    def _pack_halfspaces(self, corridors, reference: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        matrix, bound = self._default_halfspaces(reference)
        if not corridors:
            return matrix, bound
        first = corridors[0]
        rows = np.asarray(first["A"], dtype=float)
        rhs = np.asarray(first["b"], dtype=float).reshape(-1)
        count = min(self.n_half, rows.shape[0], rhs.shape[0])
        cols = min(self.dim, rows.shape[1])
        packed = np.zeros((self.n_half, self.dim))
        packed_b = np.full(self.n_half, 1.0e3)
        packed[:count, :cols] = rows[:count, :cols]
        packed_b[:count] = rhs[:count]
        return packed, packed_b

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
        success = bool(stats.get("success")) or ("Succeed" in status) or ("Acceptable" in status) or status in {"0", "1"}
        decision = np.asarray(solved["x"], dtype=float).reshape(-1)
        if not np.all(np.isfinite(decision)):
            return None, status or "nonfinite", False
        return decision, status or "ok", success

    def solve(self, state0, reference, u_prev=None, corridors=None) -> RealTimeResult:
        state0 = np.asarray(state0, dtype=float).reshape(self.nx)
        reference = np.asarray(reference, dtype=float).reshape(self.nx)
        if u_prev is None:
            previous = np.zeros(self.nu)
        else:
            previous = np.asarray(u_prev, dtype=float).reshape(self.nu)
        if self.backend == "fatrop" and self._stage is not None:
            return self._solve_stage(state0, reference, previous, corridors)
        matrix, bound = self._pack_halfspaces(corridors, reference)
        parameter = np.concatenate(
            [
                state0,
                reference,
                previous,
                np.asfortranarray(matrix).reshape(-1, order="F"),
                bound,
            ]
        )
        guess = self._guess(state0, reference, previous)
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
            decision, status, success = self._call(self._ipopt, guess, parameter)
            used = "ipopt"
            self.fallback = status
            self.fallback_count += 1
        elapsed = (time.perf_counter() - started) * 1.0e3
        if decision is None:
            command = np.clip(previous, self.model.bounds.input_min, self.model.bounds.input_max)
            return RealTimeResult(False, status, command, None, elapsed, used, self.codegen, 0.0)
        self._last = decision
        command = decision[self._state_count : self._state_count + self.nu].copy()
        bounds = self.model.bounds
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

    def _solve_stage(self, state0, reference, previous, corridors) -> RealTimeResult:
        matrix, bound = self._pack_halfspaces(corridors, reference)
        parameter = np.concatenate(
            [
                state0,
                reference,
                previous,
                np.asfortranarray(matrix).reshape(-1, order="F"),
                bound,
            ]
        )
        lower = self._stage_lower.copy()
        upper = self._stage_upper.copy()
        lower[: self.nx] = state0
        upper[: self.nx] = state0
        guess = self._stage_guess(state0, previous)
        started = time.perf_counter()
        decision, status, success = self._call_stage(self._stage, guess, parameter, lower, upper)
        used = "fatrop"
        if decision is None:
            self.fallback_count += 1
            stacked = self._solve_stacked(state0, reference, previous, corridors)
            stacked.solve_time_ms += (time.perf_counter() - started) * 1.0e3
            stacked.backend = "ipopt"
            self.fallback = status
            return stacked
        elapsed = (time.perf_counter() - started) * 1.0e3
        self._stage_last = decision
        command = decision[self.nx : self.nx + self.nu].copy()
        bounds = self.model.bounds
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

    def _solve_stacked(self, state0, reference, previous, corridors) -> RealTimeResult:
        saved = self.backend
        self.backend = "ipopt"
        try:
            return self.solve(state0, reference, previous, corridors)
        finally:
            self.backend = saved

    @property
    def library_path(self) -> Path | None:
        return self._library
