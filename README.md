# AutoTuneMPC — Real-Time NMPC & Kinodynamic Planning for ROS 2 / Nav2

**Drop-in nonlinear MPC with safe-corridor obstacle avoidance, disturbance estimation (`d_hat`), and automated Optuna weight tuning.**  
Reproduce the ROS 2 Humble benchmarks locally in 2 minutes with Docker, or test your own robot dynamics and weights directly in the browser with no login.

[**Try Free in Browser (`/try`)**](https://autotunempc.com/try) · [**Benchmark Suite vs. Nav2 MPPI (`/benchmarks`)**](https://autotunempc.com/benchmarks) · [**2-Min Docker Demo**](#build--run-the-headless-verification-suite)

https://github.com/user-attachments/assets/970caa2a-6dc9-4b11-a296-44840f252c84

![AutoTuneMPC Benchmark Overview](https://autotunempc.com/static/benchmarks/hero_benchmark_overview.png)

### What's in This Repo vs. Custom Exports

| Tier | What You Get | License / Use |
| :--- | :--- | :--- |
| **This Repo (Free Eval)** | Runnable ROS 2 Humble/Jazzy/Kilted unicycle sample (`ros2/autotunempc_sample/`), Docker + RViz2 studio demo, 9-scenario verification suite, 20 offline SIL/WCET tests | Non-commercial evaluation & benchmarking (`LICENSE-EVALUATION.txt`) |
| **Indie & Prototype Pack ($15 one-time)** | Custom plant SysID from CSV/rosbag, Optuna weight autotuning, standalone `acados`/CasADi scripts, and custom zero-Python **C++20 `acados` SQP-RTI + `nav2_core::Controller`** packages (`x86_64` + Jetson `ARM64`, zero DRM) | Solo builders, university labs, single-robot R&D prototyping |
| **Commercial License ($499)** | Same zero-DRM C++20/Python exports + multi-robot/OEM deployment rights (`LICENSE-COMMERCIAL.txt`), PDF invoice / W-9, priority integration support | Production robots, commercial services, and fleets |

> **Want to see how the compiled C++20 `acados` Nav2 plugin compares against Nav2 MPPI & Regulated Pure Pursuit?** See the full 4-suite hardware & Gazebo results at [autotunempc.com/benchmarks](https://autotunempc.com/benchmarks) (353 KB stripped binary, zero runtime heap allocations, 4.2x faster compute than MPPI).

## Unicycle ROS 2 Humble Benchmarks

All numbers below were measured inside the ROS 2 Humble Docker image (`autotunempc-ros2:humble`) running `/ws/sim/verify_controller.py` across all 9 scenarios with `enable_disturbance_observer: true` (including bounded 3-obstacle weaving on `5_slalom_3obs`, popup obstacle replanning on `6_popup_replan`, blocked-goal safe stop on `4_blocked_goal`, and 25% velocity slip / `0.15 m/s` rolling drag rejection on `8_slip_25pct` and `9_drag_0p15`).

### 50-Tick Steady-State Solve Latency (Docker ROS 2 Humble)

| Solver | Mode | Mean | p95 | Max | Throughput |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `FieldController` (`ipopt`, `N=12`) | Flagship full safe-corridor NLP | `7.29 ms` | `8.24 ms` | `8.31 ms` | `137.2 Hz` |
| `RealTimeSolver` (`sqp_rti`, `codegen=True`) | Compiled C-oracle SQP-RTI (full safe corridors + NLP slew + `d_hat`) | `2.60 ms` | `6.77 ms` | `9.10 ms` | `384.8 Hz` |
| `RealTimeSolver` (`ipopt`, `codegen=True`) | Compiled C-oracle IPOPT (full safe corridors + NLP slew + `d_hat`) | `3.02 ms` | `3.43 ms` | `3.50 ms` | `331.5 Hz` |

### Flagship Safe-Corridor `ipopt` (`solver_backend: "ipopt"`, 9/9 PASS)

Every active convex safe corridor, obstacle halfspace, and disturbance observer (`d_hat`) term runs live in the nonlinear solver (`max_dv <= 0.70`, `max_dw <= 0.80`, `0.009–0.033 m` terminal XY error on all 8 completed goals):

| Scenario | Settle Time | XY Error | Yaw Error | Max `dv` / `dw` | Min Clearance | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `1_straight_2m` | `2.46 s` | `0.014 m` | `0.0 deg` | `0.70` / `0.00` | `n/a` | `plan_ok=True` |
| `2_left_turn_90` | `3.34 s` | `0.009 m` | `2.4 deg` | `0.70` / `0.80` | `n/a` | `plan_ok=True` |
| `3_obstacle_avoid` | `6.62 s` | `0.033 m` | `1.2 deg` | `0.70` / `0.80` | `0.41 m` | `plan_ok=True` |
| `4_blocked_goal` | `>4 s` | `2.000 m` | `0.0 deg` | safe stop | `1.50 m` | `plan_ok=False` |
| `5_slalom_3obs` | `9.02 s` | `0.028 m` | `0.9 deg` | `0.52` / `0.80` | `0.36 m` | `plan_ok=True`, `weave=True` |
| `6_popup_replan` | `6.02 s` | `0.031 m` | `1.3 deg` | `0.70` / `0.80` | `0.43 m` | `plan_ok=True` |
| `7_uturn_180` | `5.44 s` | `0.031 m` | `1.9 deg` | `0.28` / `0.80` | `n/a` | `plan_ok=True` |
| `8_slip_25pct` | `2.72 s` | `0.010 m` | `0.3 deg` | `0.65` / `0.80` | `n/a` | `plan_ok=True` |
| `9_drag_0p15` | `2.54 s` | `0.013 m` | `0.0 deg` | `0.70` / `0.00` | `n/a` | `plan_ok=True` |

### Compiled C-Oracle `sqp_rti` (`solver_backend: "sqp_rti"`, 9/9 PASS)

Compiled C-codegen real-time SQP-RTI with full safe-corridor halfspaces, tuned weights, NLP slew constraints, and active `d_hat` disturbance compensation (`max_dv <= 0.70`, `max_dw <= 0.80`, `0.008–0.027 m` terminal XY error, `0.37–0.42 m` obstacle clearance):

| Scenario | Settle Time | XY Error | Yaw Error | Max `dv` / `dw` | Min Clearance | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `1_straight_2m` | `4.16 s` | `0.010 m` | `0.0 deg` | `0.70` / `0.00` | `n/a` | `plan_ok=True` |
| `2_left_turn_90` | `3.32 s` | `0.008 m` | `2.2 deg` | `0.70` / `0.80` | `n/a` | `plan_ok=True` |
| `3_obstacle_avoid` | `7.14 s` | `0.014 m` | `1.9 deg` | `0.50` / `0.80` | `0.42 m` | `plan_ok=True` |
| `4_blocked_goal` | `>4 s` | `2.000 m` | `0.0 deg` | safe stop | `1.50 m` | `plan_ok=False` |
| `5_slalom_3obs` | `8.96 s` | `0.025 m` | `0.0 deg` | `0.53` / `0.80` | `0.37 m` | `plan_ok=True`, `weave=True` |
| `6_popup_replan` | `7.56 s` | `0.014 m` | `1.3 deg` | `0.70` / `0.80` | `0.40 m` | `plan_ok=True` |
| `7_uturn_180` | `6.02 s` | `0.027 m` | `4.1 deg` | `0.70` / `0.80` | `n/a` | `plan_ok=True` |
| `8_slip_25pct` | `2.72 s` | `0.011 m` | `0.2 deg` | `0.65` / `0.65` | `n/a` | `plan_ok=True` |
| `9_drag_0p15` | `2.54 s` | `0.014 m` | `0.0 deg` | `0.70` / `0.00` | `n/a` | `plan_ok=True` |

## Auditability, Safety Heartbeat & Bundled SIL/WCET Verification

Every exported ROS 2 package (including `ros2/autotunempc_sample/`) ships with:

- **`/mpc/health` (`std_msgs/msg/String` JSON heartbeat + `/diagnostics`):** Reports real-time safety state (`OK` | `SHIFTED_FALLBACK` | `ODOM_TIMEOUT` | `BLOCKED` | `ESTOP`), `solve_ms`, `solve_ms_p95`, `wcet_ms`, `budget_ms`, `fallback_count`, `consecutive_fallbacks`, and `odom_age_ms`.
- **`METHODS_AND_TUNING.md`:** Auto-generated audit and citation specification containing discrete dynamics equations, physical/SysID parameters, exact tuned `Q` / `R` / `Rd` / `Qf` matrices matching `config/mpc_params.yaml` bit-for-bit, input/state/slew constraints, runtime safety state machine, and export-time solve latency stats.
- **`test/test_sil_wcet.py` & `test/test_smoke.py` (20 automated tests):** Offline SIL & WCET verification checking steady-state WCET vs. `control_rate_hz` budget (`wcet_ms < 1.5 * budget_ms`), multi-tier shifted-horizon fallback on NaN/overrun, `/odom` dropout hysteresis & pose-teleport recovery, `/mpc/health` schema, and `METHODS_AND_TUNING.md` completeness:
  ```bash
  python3 -m pytest -v ros2/autotunempc_sample/test/test_smoke.py ros2/autotunempc_sample/test/test_sil_wcet.py
  ```

## Build & Run the Headless Verification Suite

```bash
docker build -f ros2/Dockerfile -t autotunempc-ros2:humble .

# Flagship safe-corridor IPOPT (smoke tests + 9/9 scenarios via docker compose)
docker compose run --rm ros2-humble

# Compiled C-oracle SQP-RTI (9/9 scenarios)
docker run --rm autotunempc-ros2:humble bash -ec '
  python3 /ws/sim/fake_sim.py &
  SIM_PID=$!
  ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=false solver_backend:=sqp_rti codegen:=true &
  LAUNCH_PID=$!
  sleep 4
  set +e
  python3 /ws/sim/verify_controller.py
  STATUS=$?
  kill $LAUNCH_PID $SIM_PID 2>/dev/null || true
  exit $STATUS
'
```

## Live RViz2 Demo (Full-Bleed 60 FPS Studio Layout)

Run the dual-node safe-corridor `ipopt` stack with RViz2 (3-stage convex safe corridors, inflated obstacle halos, trimmed path, receding MPC horizon, driven trail, and `base_link`-anchored 3D HUD showing scenario, solve latency, velocities, and live `d_hat` disturbance observer):

**Terminal 1 — Launch simulator, planner, safe-corridor MPC node, and RViz2:**

```bash
xhost +local:docker
docker run --rm -it --net=host --name autotunempc-demo \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  autotunempc-ros2:humble bash -c \
  "python3 /ws/sim/fake_sim.py & exec ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=true solver_backend:=ipopt"
```

*(Or simply `docker compose up ros2-rviz`.)*

**Terminal 2 — Drive all 9 scenarios in demo pacing mode (`--demo`):**

```bash
docker exec -it autotunempc-demo bash -c "source /opt/ros/humble/setup.bash && [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; python3 /ws/sim/verify_controller.py --demo"
```

To run the compiled C-oracle backend in the same RViz2 demo, replace `solver_backend:=ipopt` with `solver_backend:=sqp_rti codegen:=true` in Terminal 1.

## License & Commercial Exports

This repository and the bundled `ros2/autotunempc_sample/` package are provided under the **AutoTuneMPC Non-Commercial Evaluation & Benchmarking License** (see [LICENSE](LICENSE) and [ros2/autotunempc_sample/LICENSE-EVALUATION.txt](ros2/autotunempc_sample/LICENSE-EVALUATION.txt)).

- **Permitted:** Cloning, building, running `colcon test` / `pytest`, running the RViz2 demo, and reproducing all published benchmarks for internal evaluation, academic research, or personal non-commercial testing.
- **Commercial / Production / Fleet Deployment:** Deploying generated controller code into commercial products, paid services, customer robots, fleets, or closed-source production firmware requires a paid **AutoTuneMPC Commercial Export** from **[https://autotunempc.com](https://autotunempc.com)** (which ships with a perpetual, royalty-free, zero-DRM `LICENSE-COMMERCIAL.txt`, full SysID & weight tuning, unlocked hardware envelopes, and zero-Python C++20 `acados` + `nav2_core::Controller` packages).
- **Third-Party Notices:** See [ros2/autotunempc_sample/THIRD_PARTY_NOTICES.txt](ros2/autotunempc_sample/THIRD_PARTY_NOTICES.txt) for upstream open-source runtime attributions (CasADi LGPL-3.0 dynamic import, IPOPT EPL-2.0, NumPy/SciPy BSD-3-Clause, ROS 2 Apache-2.0, and optional BSD-2-Clause `acados` / `HPIPM` / `BLASFEO`).
