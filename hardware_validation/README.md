# Real Hardware Validation — 18 m Loose-Dirt Slalom (32-lb 4WD Skid-Steer Rover)

Empirical closed-loop field validation of an exported C++20 `acados_sqp_rti` Nav2 controller driving a physical **32-lb (14.5 kg) 4WD skid-steer rover** (`udoo_skid`) through an **18 m static-obstacle slalom on loose dirt**.

All metrics in this directory are parsed strictly from the onboard ROS 2 Humble SQLite3 rosbag (`blaze_field_odom_20261222_202518`, `metadata.yaml` SHA-256 `9b733c6245310206696805f4faaab65ba44ad354ea2b7b563c4877c3eef00132`, `60,642` messages across `51.877 s`) by [`audit_field_slalom_bag.py`](audit_field_slalom_bag.py). Any field not recorded in the bag (such as the git build commit SHA) is explicitly marked `"not logged in bag"`.

> **Scope & Honesty Note:** This hardware run validates **static-obstacle loose-dirt trajectory tracking, high-scrub skid-steer yaw compensation, and onboard 20 Hz `acados_sqp_rti` execution** on a real outdoor 4WD rover. For controlled multi-controller dynamic-obstacle and 50-world BARN comparisons (`v1.5.0`, engine `70b0d17`), see [kaiden8/autotunempc-nav2-bench](https://github.com/kaiden8/autotunempc-nav2-bench) and [autotunempc.com/benchmarks](https://autotunempc.com/benchmarks#hardware-validation).

<p align="center">
  <img src="field_slalom_telemetry.png" alt="Real Hardware 18 m Loose-Dirt Slalom 2D XY Trajectory, Commanded vs Actual Yaw Rate, and Onboard acados_sqp_rti Timing" width="100%" />
</p>

---

## Empirical Bag Summary (`field_slalom_stats.json`)

| Metric | Empirical Value (Strictly from Rosbag) | Source Topic / Metadata |
| :--- | :--- | :--- |
| **Test Environment & Scope** | `REAL_HARDWARE` — Static-obstacle loose-dirt field test (32-lb 4WD skid-steer rover) | Onboard field recording |
| **Bag Identifier & Metadata Hash** | `blaze_field_odom_20261222_202518` (`9b733c62…eef00132`) | `metadata.yaml` (`sqlite3`, `60,642` msgs) |
| **ROS 2 Distro** | `humble` | SQLite3 `.db3` `schema.ros_distro` |
| **Solver Backend** | `acados_sqp_rti` | `/mpc/health` (`backend`) |
| **Engine Build / Commit Tag** | `not logged in bag` | Not present in `/mpc/health` or `metadata.yaml` |
| **Robot URDF Geometry** | `udoo_skid` — `0.345 m` wheelbase, `0.390 m` geometric track width, `0.0975 m` wheel radius, `0.3341 m` Nav2 costmap footprint radius | `/robot_description` & `/local_costmap/published_footprint` |
| **Active Closed-Loop Duration** | **`28.043 s`** (`t = 3.634 s → 31.678 s`, `562` MPC ticks; `51.877 s` total bag) | `/mpc/health` & `/cmd_vel` |
| **Closed-Loop Autonomy Proof** | **`563 / 563`** `/cmd_vel` messages match `/cmd_vel_nav` (`max |Δv| = 0.000000 m/s`, `max |Δω| = 0.000000 rad/s`); **`0`** `/joy` buttons pressed, **`0.0000`** stick deflection | `/cmd_vel`, `/cmd_vel_nav`, `/joy` (`398` msgs during run) |
| **Distance Traveled** | **`18.661 m`** curved slalom path (`18.735 m` total bag); **`17.887 m`** active net displacement (`17.941 m` total bag); lateral weave `y ∈ [-1.737, 0.000] m` | `/odometry/filtered` (`odom → base_link`) |
| **18 m Nav2 Goal & Final Error** | Goal `(17.950, -0.550) m` (`yaw = 0.0 rad`) → Final settled EKF `(17.9314, -0.5776) m` (**`0.0332 m` / `3.3 cm`** Euclidean error; **`0.0837 m` / `8.4 cm`** at `cmd_vel` cutoff) | `/plan` & `/odometry/filtered` |
| **Commanded Velocity Bounds** | `v_cmd ∈ [0.000, 0.720] m/s`, `ω_cmd ∈ [-0.927, +0.903] rad/s` | `/cmd_vel` (`20.01 Hz`) |
| **Actual Velocity Bounds** | EKF `v_x ∈ [-0.056, 0.762] m/s`, `ω_z ∈ [-0.756, +0.734] rad/s`; Wheel odom `v_x ∈ [-0.057, 0.794] m/s`, `ω_z ∈ [-0.839, +0.859] rad/s`; TF-rotated OAK-D Pro IMU `ω_z ∈ [-1.155, +0.918] rad/s` | `/odometry/filtered`, `/diff_drive_controller/odom`, `/oakd_pro/imu/data` |
| **Measured Loose-Dirt Tire Scrub & ICR** | Turning ticks (`|ω_wheel| ≥ 0.20 rad/s`): `ω_ekf / ω_wheel = 0.5060` → **`1.976×` effective ICR track-width factor (`49.4%` tire yaw scrubbing)**; direct IMU gyro `ω_imu / ω_wheel = 0.4671` (`2.141×`, `53.3%` scrub); longitudinal `v_ekf / v_wheel = 0.9525` (**`4.8%` longitudinal wheel slip**) | `/diff_drive_controller/odom` vs `/odometry/filtered` & `/oakd_pro/imu/data` |
| **Wheel Dead-Reckoning Drift** | Uncompensated raw wheel odometry accumulates `+0.7123 rad` net heading change vs `+0.2773 rad` actual EKF (`+1.83 m` lateral / `2.42 m` Euclidean endpoint drift over `18.66 m`) | `/diff_drive_controller/odom` vs `/odometry/filtered` |
| **Onboard `acados_sqp_rti` Latency** | `solve_ms`: **`2.296 ms` mean** / `1.619 ms` median / **`6.423 ms` p95** / `9.124 ms` p99 / **`11.084 ms` max**; `total_tick_ms`: **`3.954 ms` mean** / **`8.338 ms` p95** / **`14.770 ms` max** (`50.0 ms` budget, `20.00 Hz` loop, `1.731 ms` max jitter, **`0`** nonzero solver statuses, **`0`** fallbacks, `562/562` `state == "OK"`) | `/mpc/health` (`562` ticks) |
| **Onboard ESO Disturbance & Power** | `eso_dv ∈ [-0.0764, +0.0118] m/s`; Logic rail `12.56 V` mean (`12.15–12.71 V`), Motor rail `12.08 V` mean (`11.95–12.15 V`); Front / Rear motor current `2.60 / 2.72 A` mean (`9.53 / 10.69 A` peak) | `/mpc/health`, `/battery/state`, `/motor_battery/state`, `/motor_currents/{front,rear}` |

### Measured Topic Rates During Bag Recording

- `/mpc/health`: `20.00 Hz`
- `/cmd_vel`: `20.01 Hz` (`/cmd_vel_nav`: `20.04 Hz`)
- `/odometry/filtered` (`robot_localization` EKF): `30.00 Hz`
- `/oakd_front/vio/odom`: `30.01 Hz`
- `/laser_odom`: `25.01 Hz`
- `/diff_drive_controller/odom`: `50.01 Hz`
- `/oakd_pro/imu/data`: `99.94 Hz` (`/oakd_front/imu/data`: `100.26 Hz`)
- `/local_costmap/costmap`: `3.85 Hz` (4 persistent lethal static box clusters detected at `(5.12, +0.16)`, `(9.84, -1.60)`, `(14.43, +0.56)`, and `(15.14, -0.55) m`)

---

## Files in This Directory

- [`audit_field_slalom_bag.py`](audit_field_slalom_bag.py) — Reproducible pure-Python (`rosbags`, `numpy`, `matplotlib`, `PyYAML`) bag inspector and plot generator.
- [`field_slalom_stats.json`](field_slalom_stats.json) — Machine-readable JSON summary of all empirical metrics extracted from the rosbag.
- [`field_slalom_trajectory.csv`](field_slalom_trajectory.csv) — Synchronized 20 Hz closed-loop time-series CSV (`563` rows: `t_bag_s, t_run_s, x_ekf_m, y_ekf_m, yaw_ekf_rad, v_cmd_mps, w_cmd_radps, vx_ekf_mps, wz_ekf_radps, vx_wheel_mps, wz_wheel_radps, wz_imu_base_z_radps, solve_ms, total_tick_ms`).
- [`field_slalom_telemetry.png`](field_slalom_telemetry.png) — 3-panel telemetry plot (2D XY slalom path + static costmap boxes + wheel-odom slip drift, commanded vs wheel/EKF/IMU yaw rate, and linear speed + onboard `acados_sqp_rti` solve time).

*(Raw `.db3` rosbag files are intentionally excluded from git to keep the public examples repository lightweight.)*

## Reproducing the Bag Audit Locally

Given a local copy of the ROS 2 bag directory (`metadata.yaml` + `.db3`):

```bash
pip install rosbags numpy matplotlib pyyaml
python3 hardware_validation/audit_field_slalom_bag.py \
  --bag ~/blaze_field_bags/blaze_field_odom_20261222_202518 \
  --out-dir hardware_validation
```
