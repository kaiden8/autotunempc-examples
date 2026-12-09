# autotunempc_sample (Public Evaluation Unicycle Sample)

Public non-commercial evaluation sample of the unicycle ROS 2 controller package (`autotunempc_sample`) for ROS 2 Humble, Jazzy, and Kilted, governed by `LICENSE-EVALUATION.txt` (`LicenseRef-AutoTuneMPC-Evaluation`). Not a hardware safety loop. Custom SysID, hardware presets (`turtlebot4`, `clearpath_jackal`, `f1tenth_ackermann`, `generic_rover`), multi-circle / Ackermann / USV / quadcopter / 1-DOF electromechanical exports, and zero-Python C++20 `acados` + `nav2_core::Controller` packages are available starting with the **$15 Indie Pack** (solo builders, university labs, and single-robot R&D) or the **$499 Commercial License** (perpetual, royalty-free, zero-DRM `LICENSE-COMMERCIAL.txt` for commercial, fleet, and closed-source production deployments) at https://autotunempc.com. See `THIRD_PARTY_NOTICES.txt` for upstream open-source attributions.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select autotunempc_sample
source install/setup.bash
ros2 launch autotunempc_sample mpc_controller.launch.py
```

The launch file starts two nodes. `planner_node` replans at 4 Hz (2 to 5 Hz via `replan_period_s`) from `/odom`, `/goal_pose`, and an optional `/obstacles` PoseArray or costmap. It publishes `/mpc/planned_path`. `mpc_node` is the fast controller. It tracks that path, publishes `/mpc/horizon` and `/cmd_vel`, and publishes hover thrust or zero velocity when `/mpc/plan_ok` is false or `/odom` goes stale. A replan runs in the planner process, so it does not block the control timer.

`colcon build` also runs `scripts/compile_codegen.sh` (`gcc -O3 -shared -fPIC`, no acados CMake). Launch the compiled real-time loop with:

```bash
ros2 launch autotunempc_sample mpc_controller.launch.py solver_backend:=sqp_rti codegen:=true control_rate_hz:=20
```

`solver_backend:=ipopt codegen:=true` keeps the IPOPT node and loads the compiled oracle. `control_rate_hz:=50` is the fast end of the same timer. The default launch is still IPOPT.

Offline smoke and SIL/WCET verification suite, with no ROS graph:

```bash
python3 -m pytest test/test_smoke.py test/test_sil_wcet.py
```

See `METHODS_AND_TUNING.md` for the complete discrete dynamics equations, tuned `Q`/`R`/`Rd`/`Qf` matrices, constraints, safety state machine (`/mpc/health`), and measured solve-time statistics.

`enable_stamped_cmd_vel` defaults to false. The node advertises one `/cmd_vel` publisher: `geometry_msgs/msg/Twist` when false, `geometry_msgs/msg/TwistStamped` when true. Stamped messages use the node clock and `cmd_vel_frame_id` (default `base_link`).

For `ackermann` vehicles, `ackermann_twist_mode` in `config/mpc_params.yaml` defaults to `"yaw_rate"`, converting internal steering angle $\delta$ (`rad`) into true body yaw rate $\dot{\psi} = v \tan(\delta) / (L (1 + K_{\text{us}} v^2))$ (`rad/s`) on `Twist.angular.z` (standard ROS 2 / Nav2 convention). Set `ackermann_twist_mode: "steering_angle"` only if your hardware bridge expects raw steering angle (`rad`) in `Twist.angular.z`. See `THIRD_PARTY_NOTICES.txt` alongside `LICENSE-EVALUATION.txt` for third-party runtime notices.

`actuator_delay_steps` in `config/mpc_params.yaml` is the number of commands already in flight. 0 leaves the solve unchanged. The node clears that FIFO on startup, when `/odom` goes stale, and when the safe stop publishes zero velocity.

## Using With Nav2

The controller is a Nav2-shaped local planner, not a replacement for the whole Nav2 stack. Humble and Jazzy keep `enable_stamped_cmd_vel: false` and publish `geometry_msgs/msg/Twist`. Set it true, in `config/mpc_params.yaml`, to publish `geometry_msgs/msg/TwistStamped` with `header.stamp` from the node clock and `header.frame_id` from `base_frame` (default `base_link`). Rolling can use the stamped message.

`global_frame` is `map`, `odom_frame` is `odom`, and `transform_tolerance` is `0.2` seconds. When `/goal_pose`, `/obstacles`, or `/local_costmap/costmap` arrives in another frame, both `planner_node` and `mpc_node` ask `tf2_ros` for the planar `(x, y, yaw)` transform into `odom`. If TF is unavailable or stale, the message is rejected with a throttled warning rather than using untransformed coordinates. OccupancyGrid cells `>= 100` are lethal.

`use_sim_time` is a launch argument and a node parameter. The `/odom` watchdog reads the node clock, so Gazebo and rosbag playback do not age out on wall time. Remap the command with `cmd_vel_topic` (default `/cmd_vel`). The Nav2 bridge publishes `/cmd_vel_nav` for `nav2_collision_monitor` or `twist_mux`.

```bash
ros2 launch autotunempc_sample nav2_bridge.launch.py use_sim_time:=true
```

Edit `autotunempc_sample/hooks.py` to change the outgoing message (`map_control_to_msg`), the obstacle list (`ingest_custom_obstacles`), or to force a stop (`pre_command_safety_check`). Speed limits, `observer_gain`, and `odom_timeout_s` also update from `ros2 param set` without rebuilding the compiled oracle. The generated solver stays in `mpc_node.py`. Weights and frames stay in `config/mpc_params.yaml`.
