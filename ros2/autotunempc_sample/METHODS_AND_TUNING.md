# Methods, Dynamics & MPC Tuning Specification

Auto-generated audit and reproducibility specification bundled with this ROS 2 controller package.

## 1. System & Solver Provenance

| Field | Value |
| :--- | :--- |
| Plant Class | `UnicycleKinematicModel` (`unicycle_kinematics`) |
| State / Input / Disturbance Dimensions | `nx = 3`, `nu = 2`, `nd = 2` |
| Sample Period (`dt`) | `0.1 s` (`10.0 Hz` nominal) |
| Prediction Horizon (`N`) | `12` steps (`1.20 s` lookahead) |
| Discretization | 4th-order Runge-Kutta (RK4, dt = 0.1 s) with smooth speed gate |
| Default Solver Backend | `ipopt` (optional compiled `sqp_rti` / `fatrop` via `scripts/compile_codegen.sh`) |
| Safe-Corridor Halfspaces | `enabled` |
| Actuator Delay Compensation | `0` step(s) (`0.0 ms`) |
| Offset-Free Disturbance Observer | `enabled` (gain `0.25`, LPF cutoff `1.0 Hz`) |
| Engine Commit | `7ca8bbe846a90a1465d04658e8cc1223c70bbf05` |

## 2. Discrete Dynamics Equations

State $x = [p_x, p_y, \theta]^\top$, control $u = [v, \omega]^\top$, disturbance $d = [d_x, d_y]^\top$:

$$\dot{p}_x = v \cos(\theta) + d_x, \quad \dot{p}_y = v \sin(\theta) + d_y, \quad \dot{\theta} = \omega$$

Discretized via explicit 4-stage RK4 with step size $\Delta t = 0.1\,\text{s}$: $x_{k+1} = f_{\text{RK4}}(x_k, u_k, d_k) + \hat{b}_k$.

### Physical Parameters

| Parameter | Value |
| :--- | :--- |
| `dt` | `0.1` |
| `speed_floor_smoothing` | `0.001` |

## 3. System Identification (SysID)

Nominal plant parameters were used for this export (no drive-log SysID payload attached). To populate fitted parameters, estimated actuator delay, and 1/15-step holdout RMSE automatically, run `POST /v1/sysid/fit` and pass the result in `sysid_report` when exporting.

## 4. Optimal Control Formulation & Tuned Weight Matrices

At each tick $k$, the receding-horizon NLP minimizes:

$$J = \sum_{i=0}^{N-1} \left( \|x_i - x_i^{\text{ref}}\|_Q^2 + \|u_i - u_i^{\text{ref}}\|_R^2 + \|\Delta u_i\|_{R_d}^2 \right) + \|x_N - x_N^{\text{ref}}\|_{Q_f}^2 + \rho_1 \|s\|_1 + \rho_2 \|s\|_2^2$$

subject to $x_{i+1} = f_{\text{disc}}(x_i, u_i, d_i) + \hat{b}_k$, box bounds, slew constraints $\Delta u_i = u_i - u_{i-1}$, and active convex safe-corridor halfspaces $A_i p_i \le b_i + s_i$.

### Stage State Weight `Q`
```python
Q = [
  [14.0, 0.0, 0.0],
  [0.0, 14.0, 0.0],
  [0.0, 0.0, 6.0]
]
```

### Control Effort Weight `R`
```python
R = [
  [0.05, 0.0],
  [0.0, 0.03]
]
```

### Control Slew Weight `Rd` (`R_du`)
```python
Rd = [
  [0.02, 0.0],
  [0.0, 0.015]
]
```

### Terminal State Weight `Qf`
```python
Qf = [
  [40.0, 0.0, 0.0],
  [0.0, 40.0, 0.0],
  [0.0, 0.0, 14.0]
]
```

## 5. State, Input & Slew Constraints

| Vector | Lower Bound | Upper Bound |
| :--- | :--- | :--- |
| State `x` (`nx=3`) | `[-1000000.0, -1000000.0, -1000000.0]` | `[1000000.0, 1000000.0, 1000000.0]` |
| Input `u` (`nu=2`) | `[0.0, -1.2]` | `[1.2, 1.2]` |
| Slew `du` (`nu=2`) | `[-0.7, -0.8]` | `[0.7, 0.8]` |

## 6. Runtime Safety Architecture

- **Multi-tier shifted-horizon fallback (`ShiftedHorizonFallback`):** Caches the last valid control sequence `u[0..N-1]`. On solver overrun, non-convergence, or non-finite state/output, steps through the shifted valid tail `u[1], u[2], ...` while smoothly ramping velocity toward the safe stop (`0` or hover thrust) within `[du_min, du_max]` for up to `max_fallback_steps = 2` ticks (`SHIFTED_FALLBACK`), then transitions to controlled safe stop (`ESTOP`).
- **Odometry watchdog with hysteresis (`OdomWatchdog`):** Rejects NaN/Inf and sudden twist spikes, latches `ODOM_TIMEOUT` past `odom_timeout_s` (`0.15 s` default) while smoothly ramping velocity to zero, and requires `odom_recovery_samples` (`3`) consecutive fresh packets before re-engaging.
- **Safety heartbeat (`/mpc/health`):** Publishes compact JSON (`std_msgs/msg/String`) every control tick with `state` (`OK` | `SHIFTED_FALLBACK` | `ODOM_TIMEOUT` | `BLOCKED` | `ESTOP`), `solve_ms`, `solve_ms_p95`, `wcet_ms`, `budget_ms`, `fallback_count`, `consecutive_fallbacks`, and `odom_age_ms` (plus `diagnostic_msgs/DiagnosticArray` on `/diagnostics` when `diagnostic_msgs` is installed).

## 7. Measured Solve-Time & SIL/WCET Verification

Export-time steady-state solve profile (host CPU, uncompiled IPOPT baseline):

| Metric | Measured Value |
| :--- | :--- |
| Solver | `ipopt` (5 timed ticks after warmup) |
| Mean Solve Time | `1.656 ms` |
| p95 Solve Time | `2.784 ms` |
| Worst-Case Execution Time (WCET) | `3.157 ms` |
| Control Period Budget (`dt`) | `100.0 ms` (`96.8%` headroom) |

To run the bundled offline Software-in-the-Loop (SIL) & WCET verification suite on your target machine:

```bash
python3 -m pytest -v test/test_smoke.py test/test_sil_wcet.py
```

Note: Offline-tuned controller export. Validate physical limits, emergency stops, and field behavior on hardware before autonomous deployment.
