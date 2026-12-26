# 4WD Skid-Steer Field Rover — ROS 2 / Nav2 Example Pack

Self-contained configuration templates and a realistic 5-state $C^\infty$ radius-of-curvature (ROC) `icr_skid_steer` SysID artifact for deploying a compiled, zero-Python C++20 `acados` SQP-RTI Nav2 controller (`autotunempc::MpcNav2Controller`) on a 4WD skid-steer rover.

- **Full step-by-step guide:** [Sim-to-Real Quickstart Guide](https://autotunempc.com/docs/sim-to-real-quickstart)
- **Audited 12-trial 4WD headland & Phase 3.5 benchmarks:** [autotunempc.com/benchmarks#skid-steer-headland](https://autotunempc.com/benchmarks#skid-steer-headland)
- **Hosted API & x402 agent reference (33 routes, 13 paid):** [api.autotunempc.com/llms.txt](https://api.autotunempc.com/llms.txt)

> **Safety notice:** Offline identification and simulation do not replace hardware safety loops. Always deploy physical rovers with independent hardware E-stops, firmware velocity/torque limits, and staged bench/tethered testing.

---

## Files in This Pack

| File | Purpose |
| :--- | :--- |
| [`sysid_fit_example.json`](sysid_fit_example.json) | Realistic 5-state ROC `icr_skid_steer` SysID output (`track_width_factor`, `roc_delta_chi`, `roc_transition_radius_m`, `roc_delta_x_icr`, `tau_v`, `tau_omega`, and the 3-way `baseline_comparison` holdout gate: `diff_drive` vs. `constant_icr` vs. `roc_icr`). |
| [`nav2_params_skid_steer.yaml`](nav2_params_skid_steer.yaml) | Nav2 `controller_server` + rectangular `0.62 m × 0.50 m` costmap configuration for `autotunempc::MpcNav2Controller`, including `enable_online_terrain_adaptation`, `terrain_imu_topic`, `enable_disturbance_observer`, `jitter_log_csv_path`, `enable_mlockall`, and `rt_priority`. |
| [`ekf_skid_steer_odom.yaml`](ekf_skid_steer_odom.yaml) | Minimal `skid_steer_odom_node` + `robot_localization` (`ekf_filter_node`) YAML with raw wheel-encoder yaw disabled and IMU gyro + slip/bump-inflated wheel twist covariance wired cleanly. |

---

## End-to-End Workflow

### 1. Record a ~2-Minute Multi-Radius Calibration Bag

Drive straight speed steps, wide arcs ($R \approx 3\text{--}5\text{ m}$), medium arcs ($R \approx 1.5\text{--}2.5\text{ m}$), tight headland turns ($R \approx 0.7\text{--}1.2\text{ m}$), and S-curve weaves in both directions while recording:

```bash
ros2 bag record -o calib_bag /cmd_vel /odometry/filtered /imu/data
```

Do **not** fit tire scrub against raw `diff_drive_controller` wheel-encoder yaw: geometric $(v_R - v_L) / B$ hides scrub and contradicts IMU `angular_velocity.z`. Always supply `/odometry/filtered` from fused or exteroceptive localization (`robot_localization` EKF with IMU yaw, LiDAR ICP, VIO, or RTK-GPS).

### 2. Fit the 5-State ROC `icr_skid_steer` Model & Check the 3-Way Holdout Gate

Convert the recorded bag to a uniform 20 Hz CSV with [`../tools/rosbag_to_sysid_csv.py`](../tools/rosbag_to_sysid_csv.py) (uses pure-Python `rosbags` for `.db3`/`.mcap` without needing ROS 2 sourced), then run `POST https://api.autotunempc.com/v1/sysid/fit` (`$0.25` Base USDC or `5 solve credits`) or inspect locally with the CLI (`pip install autotunempc-cli[rosbag]`):

```bash
python3 ../tools/rosbag_to_sysid_csv.py \
  --bag calib_bag --cmd /cmd_vel --odom /odometry/filtered --imu /imu/data --out calib_log.csv
autotunempc inspect calib_bag --json
```

Inspect `diagnostics.baseline_comparison` in the returned JSON (see [`sysid_fit_example.json`](sysid_fit_example.json)):

- `diff_drive_holdout_rmse` vs. `constant_icr_holdout_rmse` vs. `roc_icr_holdout_rmse` on the untouched chronological holdout split.
- Secondary and ROC terms (`y_icr_bias`, `turn_drag`, `roc_delta_chi`, `roc_delta_x_icr`) automatically snap to `0.0` unless they cut 15-step holdout RMSE by at least **2%**.

### 3. Export & Build the Zero-Python C++20 `acados` Nav2 Package

Send `plant_config` from your SysID output to `POST https://api.autotunempc.com/v1/export/ros2-cpp-package` (with `"target": "ros2_cpp_package"` and `"nav2_plugin": true`) — or preview the package manifest for free first using [`../export_controller.py`](../export_controller.py):

```bash
python3 ../export_controller.py --target ros2_cpp_package --preview
```

Compile the exported package with `acados` SQP-RTI enabled and run `test_sil_wcet_noalloc` to confirm `allocs=0`:

```bash
colcon build --packages-select autotunempc_cpp_controller \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DAUTOTUNEMPC_USE_ACADOS=ON \
    -DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=ON \
    -DAUTOTUNEMPC_BUNDLE_ACADOS_LIBS=ON

colcon test --packages-select autotunempc_cpp_controller \
  --ctest-args -R test_sil_wcet_noalloc --event-handlers console_direct+
```

### 4. Wire Slip-Resilient Odometry, Online Terrain Adaptation & RT Jitter Logging

1. Launch `skid_steer_odom_node` alongside `robot_localization`'s `ekf_node` using [`ekf_skid_steer_odom.yaml`](ekf_skid_steer_odom.yaml).
2. Configure Nav2 `controller_server` with [`nav2_params_skid_steer.yaml`](nav2_params_skid_steer.yaml):
   - `enable_online_terrain_adaptation: true` runs `TerrainIcrAdapter` (zero-alloc delay-aligned 1D RLS) and writes live `alpha_terrain` into the `acados` runtime stage parameter `p` (`AUTOTUNEMPC_HAS_TERRAIN_PARAM=1`) without recompiling C code.
   - Start with `enable_disturbance_observer: false` while validating SysID and `alpha_terrain`, then enable DOB to absorb additive side-slope or drag biases (`OffsetFreePredictor` receives live `alpha_terrain` so DOB and terrain adaptation do not fight).
   - `jitter_log_csv_path`, `enable_mlockall`, and `rt_priority` capture zero-allocation loop timing and separate OS/DDS scheduler preemption from solver latency.

---

## When to Stick with RPP, DWPP, or MPPI Instead

From our audited 12-trial Ignition Gazebo headland loop ([autotunempc.com/benchmarks#skid-steer-headland](https://autotunempc.com/benchmarks#skid-steer-headland)):

- **AutoTuneMPC (5D ICR `acados`)** held **`3.45 cm`** headland CTE RMSE (`7.22 cm` max), **`25.1 cm`** min OBB clearance around the unmapped crate, **`24.55 s`** mean lap, **`2.88 / 5.54 / 8.89 ms`** latency (`0.649 ms` core solve), **`19.3%`** CPU, and **`allocs = 0`** across 12/12 trials.
- **Nav2 RPP / DWPP (PR #5783)** remain lightest on CPU (`1.23–1.28 ms` mean, `15.8–16.1%` CPU) with zero SysID calibration — prefer them on low-scrub indoor diff-drive robots or wide lanes where `12–27 cm` headland overshoot is harmless.
- **Nav2 MPPI (`B=2000`)** delivered the tightest straight crop-row CTE (`1.54 cm` RMSE / `5.43 cm` max) and smoothest actuator commands (`0.18 m/s²` / `0.41 rad/s²` RMS slew) without SysID — prefer it when you have CPU headroom (`34.3%` CPU, `32.23 ms` WCET) and can accept slower lap times (`32.84 s`).
