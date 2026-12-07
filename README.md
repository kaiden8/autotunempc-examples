# AutoTuneMPC Examples

ROS 2 Humble verification harness, interactive RViz2 demo, Python API clients, and empirical closed-loop benchmarks for exported AutoTuneMPC controllers (`ros2/autotunempc_sample/`).

## Unicycle ROS 2 Humble Benchmarks

All numbers below were measured inside the ROS 2 Humble Docker image (`autotunempc-ros2:humble`) running `/ws/sim/verify_controller.py` across all 9 scenarios with `enable_disturbance_observer: true` (including bounded 3-obstacle weaving on `5_slalom_3obs`, popup obstacle replanning on `6_popup_replan`, blocked-goal safe stop on `4_blocked_goal`, and 25% velocity slip / `0.15 m/s` rolling drag rejection on `8_slip_25pct` and `9_drag_0p15`).

### 50-Tick Steady-State Solve Latency (Docker ROS 2 Humble)

| Solver | Mode | Mean | p95 | Max | Throughput |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `MPCController` (`ipopt`, `N=12`) | Flagship full safe-corridor NLP | `8.93 ms` | `9.06 ms` | `9.15 ms` | `111.9 Hz` |
| `RealTimeSolver` (`sqp_rti`, `codegen=True`) | Compiled C oracle SQP-RTI | `3.21 ms` | `3.26 ms` | `3.42 ms` | `312.0 Hz` |
| `RealTimeSolver` (`ipopt`, `codegen=True`) | Compiled C oracle IPOPT | `1.50 ms` | `1.57 ms` | `1.60 ms` | `667.7 Hz` |

### Flagship Safe-Corridor `ipopt` (`solver_backend: "ipopt"`, 9/9 PASS)

Every active convex safe corridor, obstacle halfspace, and disturbance observer (`d_hat`) term runs live in the nonlinear solver (`max_dv <= 0.70`, `max_dw <= 0.80`, `0.005–0.031 m` terminal XY error on all 8 completed goals):

| Scenario | Settle Time | XY Error | Yaw Error | Max `dv` / `dw` | Min Clearance | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `1_straight_2m` | `2.50 s` | `0.009 m` | `0.0 deg` | `0.70` / `0.00` | `n/a` | `plan_ok=True` |
| `2_left_turn_90` | `3.34 s` | `0.005 m` | `3.6 deg` | `0.70` / `0.80` | `n/a` | `plan_ok=True` |
| `3_obstacle_avoid` | `7.14 s` | `0.015 m` | `1.3 deg` | `0.51` / `0.80` | `0.43 m` | `plan_ok=True` |
| `4_blocked_goal` | `>4 s` | `2.000 m` | `0.0 deg` | safe stop | `1.50 m` | `plan_ok=False` |
| `5_slalom_3obs` | `8.68 s` | `0.031 m` | `0.8 deg` | `0.52` / `0.80` | `0.36 m` | `plan_ok=True`, `weave=True` |
| `6_popup_replan` | `4.94 s` | `0.008 m` | `0.7 deg` | `0.70` / `0.80` | `0.40 m` | `plan_ok=True` |
| `7_uturn_180` | `5.54 s` | `0.030 m` | `1.7 deg` | `0.29` / `0.80` | `n/a` | `plan_ok=True` |
| `8_slip_25pct` | `2.74 s` | `0.012 m` | `0.0 deg` | `0.65` / `0.00` | `n/a` | `plan_ok=True` |
| `9_drag_0p15` | `2.64 s` | `0.014 m` | `0.2 deg` | `0.70` / `0.80` | `n/a` | `plan_ok=True` |

### Compiled C-Oracle `sqp_rti` (`solver_backend: "sqp_rti"`, 9/9 PASS)

Compiled C-codegen real-time SQP-RTI (`max_dv <= 0.61`, `max_dw <= 0.80`, `0.003–0.035 m` terminal XY error on all 8 completed goals):

| Scenario | Settle Time | XY Error | Yaw Error | Max `dv` / `dw` | Min Clearance | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `1_straight_2m` | `2.06 s` | `0.035 m` | `0.0 deg` | `0.50` / `0.00` | `n/a` | `plan_ok=True` |
| `2_left_turn_90` | `3.04 s` | `0.023 m` | `3.7 deg` | `0.49` / `0.59` | `n/a` | `plan_ok=True` |
| `3_obstacle_avoid` | `4.44 s` | `0.003 m` | `2.4 deg` | `0.58` / `0.80` | `0.37 m` | `plan_ok=True` |
| `4_blocked_goal` | `>4 s` | `1.930 m` | `0.0 deg` | safe stop | `1.43 m` | `plan_ok=False` |
| `5_slalom_3obs` | `6.16 s` | `0.003 m` | `2.2 deg` | `0.39` / `0.80` | `0.22 m` | `plan_ok=True`, `weave=True` |
| `6_popup_replan` | `5.84 s` | `0.003 m` | `3.9 deg` | `0.61` / `0.80` | `0.24 m` | `plan_ok=True` |
| `7_uturn_180` | `3.66 s` | `0.014 m` | `3.6 deg` | `0.32` / `0.40` | `n/a` | `plan_ok=True` |
| `8_slip_25pct` | `2.84 s` | `0.035 m` | `0.0 deg` | `0.50` / `0.00` | `n/a` | `plan_ok=True` |
| `9_drag_0p15` | `2.54 s` | `0.027 m` | `0.0 deg` | `0.50` / `0.00` | `n/a` | `plan_ok=True` |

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
docker exec -it autotunempc-demo python3 /ws/sim/verify_controller.py --demo
```

To run the compiled C-oracle backend in the same RViz2 demo, replace `solver_backend:=ipopt` with `solver_backend:=sqp_rti codegen:=true` in Terminal 1.
