# AutoTuneMPC Examples

ROS 2 Humble verification harness and benchmark results for exported AutoTuneMPC controllers (`general-mpc-engine`).

## Unicycle ROS 2 Humble Benchmark (`solver_backend: "sqp_rti"`, `enable_disturbance_observer: true`)

* **Solve latency (50 steady-state ticks, compiled C oracle):** `sqp_rti` `3.21 ms` mean / `3.25 ms` p95 / `3.34 ms` max vs. `ipopt` `7.72 ms` mean / `7.85 ms` p95 / `7.93 ms` max.
* **Closed-loop verification (`verify_controller.py`):** 9/9 scenarios passing (`0.005–0.065 m` XY tracking error on completed goals, safe stop with `plan_ok: false` on blocked goal, and convergence under 25% velocity slip and `0.15 m/s` rolling drag).

| Scenario | Settle Time | XY Error | Yaw Error | Min Clearance | `plan_ok` |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `1_straight_2m` | `3.50 s` | `0.020 m` | `0.8 deg` | `n/a` | `True` |
| `2_left_turn_90` | `8.14 s` | `0.009 m` | `4.4 deg` | `n/a` | `True` |
| `3_obstacle_avoid` | `11.86 s` | `0.010 m` | `5.4 deg` | `0.86 m` | `True` |
| `4_blocked_goal` | `>4 s` | `2.000 m` | `0.1 deg` | `1.50 m` | `False` |
| `5_slalom_3obs` | `10.68 s` | `0.005 m` | `4.2 deg` | `0.53 m` | `True` |
| `6_popup_replan` | `10.16 s` | `0.065 m` | `6.4 deg` | `0.30 m` | `True` |
| `7_uturn_180` | `7.88 s` | `0.011 m` | `8.1 deg` | `n/a` | `True` |
| `8_slip_25pct` | `3.94 s` | `0.025 m` | `0.1 deg` | `n/a` | `True` |
| `9_drag_0p15` | `3.74 s` | `0.023 m` | `0.0 deg` | `n/a` | `True` |
