# autotunempc_sample

Apache-2.0 unicycle reference ROS 2 package for Humble, Jazzy, and Kilted. It pairs a 2–5 Hz safe-corridor replanner (`planner_node`) with a nonlinear MPC tracking node (`mpc_node`) that can run IPOPT or the compiled C-oracle `sqp_rti` path. The package also includes online disturbance estimation (`d_hat`), `/mpc/health` telemetry, and offline SIL/WCET tests. It is not a certified hardware safety loop.

> **Scope:** This repository package is the Apache-2.0 Python + compiled C-oracle unicycle reference. It is not the zero-allocation C++20 `nav2_core::Controller` (`acados`) plugin, and it is not the LiDAR tracker in [`../lidar_obstacle_tracker_cpp/`](../lidar_obstacle_tracker_cpp/). See [`LICENSE`](LICENSE) and [`THIRD_PARTY_NOTICES.txt`](THIRD_PARTY_NOTICES.txt) for the package license and upstream runtime attributions.

## Quick Start

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select autotunempc_sample
source install/setup.bash
ros2 launch autotunempc_sample mpc_controller.launch.py
```

`colcon build` also runs `scripts/compile_codegen.sh` (`gcc -O3 -shared -fPIC`, no acados CMake). Launch the compiled loop with:

```bash
ros2 launch autotunempc_sample mpc_controller.launch.py solver_backend:=sqp_rti codegen:=true control_rate_hz:=20
```

`solver_backend:=ipopt codegen:=true` keeps the IPOPT node and loads the compiled oracle. `control_rate_hz:=50` is the fast end of the same timer. The default launch is still IPOPT.

Offline smoke and SIL/WCET verification, with no ROS graph:

```bash
python3 -m pytest test/test_smoke.py test/test_sil_wcet.py
```

See [`METHODS_AND_TUNING.md`](METHODS_AND_TUNING.md) for the discrete dynamics equations, tuned `Q`/`R`/`Rd`/`Qf` matrices, constraints, safety state machine (`/mpc/health`), and measured solve-time statistics. Per-scenario results are in [`ROBUSTNESS_REPORT.md`](ROBUSTNESS_REPORT.md).

## Architecture & Topics

The launch file starts two nodes. `planner_node` replans at 4 Hz (2 to 5 Hz via `replan_period_s`) from `/odom`, `/goal_pose`, and an optional `/obstacles` PoseArray or costmap. It publishes `/mpc/planned_path`. `mpc_node` tracks that path, publishes `/mpc/horizon` and `/cmd_vel`, and publishes zero velocity when `/mpc/plan_ok` is false or `/odom` goes stale. A replan runs in the planner process, so it does not block the control timer.

| Topic | Direction | Role |
| :--- | :--- | :--- |
| `/odom` | subscribe | Pose and twist for tracking and the odometry watchdog |
| `/goal_pose` | subscribe | Planner goal |
| `/obstacles` | subscribe | Optional PoseArray obstacles |
| `/local_costmap/costmap` | subscribe | Optional Nav2 costmap, when the bridge is used |
| `/mpc/planned_path` | publish | Planner path consumed by `mpc_node` |
| `/mpc/plan_ok` | publish | Planner health; false commands a zero-velocity stop |
| `/mpc/horizon` | publish | Predicted horizon |
| `/cmd_vel` | publish | Unicycle command (`Twist`, or `TwistStamped` when stamped mode is on) |
| `/mpc/health` | publish | Controller health telemetry |

## Key Parameters (`config/mpc_params.yaml`)

The live values live in [`config/mpc_params.yaml`](config/mpc_params.yaml).

| Parameter | Default | Meaning |
| :--- | :--- | :--- |
| `enable_stamped_cmd_vel` | `false` | `false` publishes one `geometry_msgs/msg/Twist` on `/cmd_vel`. `true` publishes one `geometry_msgs/msg/TwistStamped` instead. |
| `cmd_vel_frame_id` | `base_link` | Stamped `header.frame_id`. If this value is empty, the node falls back to `base_frame`. |
| `base_frame` | `base_link` | Fallback frame for an empty `cmd_vel_frame_id`, and the frame used by the HUD marker. |
| `actuator_delay_steps` | `0` | Commands already in flight. `0` leaves the solve unchanged. The FIFO clears on startup, when `/odom` goes stale, and when the safe stop publishes zero velocity. |
| `odom_timeout_s` | `0.15` | Controller odometry watchdog. |
| `solver_backend` | `ipopt` | `ipopt` or `sqp_rti`. |
| `cmd_vel_topic` | `/cmd_vel` | Command remap. |
| `global_frame` / `odom_frame` | `map` / `odom` | TF frames used when incoming messages are not already in `odom`. |

`enable_stamped_cmd_vel` defaults to false. Stamped messages use the node clock. `header.frame_id` comes from `cmd_vel_frame_id`; `base_frame` is used only when `cmd_vel_frame_id` is empty, and for the HUD marker.

## Using With Nav2 & Custom Hooks

The controller is a Nav2-shaped local planner, not a replacement for the whole Nav2 stack.

`global_frame` is `map`, `odom_frame` is `odom`, and `transform_tolerance` is `0.2` seconds. When `/goal_pose`, `/obstacles`, or `/local_costmap/costmap` arrives in another frame, both `planner_node` and `mpc_node` ask `tf2_ros` for the planar `(x, y, yaw)` transform into `odom`. If TF is unavailable or stale, the message is rejected with a throttled warning rather than using untransformed coordinates. OccupancyGrid cells `>= 100` are lethal.

`use_sim_time` is a launch argument and a node parameter. The `/odom` watchdog reads the node clock, so Gazebo and rosbag playback do not age out on wall time. Remap the command with `cmd_vel_topic` (default `/cmd_vel`). The Nav2 bridge publishes `/cmd_vel_nav` for `nav2_collision_monitor` or `twist_mux`.

```bash
ros2 launch autotunempc_sample nav2_bridge.launch.py use_sim_time:=true
```

Edit `autotunempc_sample/hooks.py` to change the outgoing message (`map_control_to_msg`), the obstacle list (`ingest_custom_obstacles`), or to force a stop (`pre_command_safety_check`). Speed limits, `observer_gain`, and `odom_timeout_s` also update from `ros2 param set` without rebuilding the compiled oracle. The generated solver stays in `mpc_node.py`. Weights and frames stay in `config/mpc_params.yaml`.
