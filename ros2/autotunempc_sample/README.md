# autotunempc_sample

Untuned Apache-2.0 reference ROS 2 package for a unicycle NMPC controller. Verified on ROS 2 Humble and Jazzy (and compatible with Rolling). Offline-tuned export architecture; not a hardware safety loop.

## Build & Verify

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select autotunempc_sample
source install/setup.bash
python3 -m pytest -q test/test_smoke.py
```

`colcon build` also runs `scripts/compile_codegen.sh` (`gcc -O3 -shared -fPIC`, no acados CMake toolchain required). The offline smoke test runs 15 checks with no ROS graph required.

## Launch

Standard two-node launch (IPOPT default):

```bash
ros2 launch autotunempc_sample mpc_controller.launch.py
```

Compiled real-time SQP-RTI loop (20–50 Hz):

```bash
ros2 launch autotunempc_sample mpc_controller.launch.py solver_backend:=sqp_rti codegen:=true control_rate_hz:=20
```

* `planner_node` replans at 2–5 Hz (`replan_period_s`) from `/odom`, `/goal_pose`, and `/obstacles` (or a Nav2 costmap) and publishes `/mpc/planned_path`, `/mpc/corridors`, and `/mpc/plan_ok`.
* `mpc_node` tracks the planned path in a separate process, publishes `/mpc/horizon` and `/cmd_vel`, and commands a safe stop when `/mpc/plan_ok` is false or `/odom` exceeds `odom_timeout_s`.

## Using With Nav2

```bash
ros2 launch autotunempc_sample nav2_bridge.launch.py use_sim_time:=true
```

* Subscribes to `/local_costmap/costmap` (cells `>= 100` treated as lethal) and publishes `/cmd_vel_nav` for `nav2_collision_monitor` or `twist_mux`.
* `enable_stamped_cmd_vel` defaults to `false` (`Twist`). Set it to `true` in `config/mpc_params.yaml` for `TwistStamped` on `cmd_vel_frame_id` (`base_link`).
* `global_frame` (`map`), `odom_frame` (`odom`), and `transform_tolerance` (`0.2 s`) transform `/goal_pose` and costmaps via `tf2_ros` when available.
* `use_sim_time:=true` keeps the `/odom` watchdog on the simulation clock.

## Customization

Edit `autotunempc_sample/hooks.py` to customize outgoing messages (`map_control_to_msg`), inject obstacles (`ingest_custom_obstacles`), or enforce custom e-stops (`pre_command_safety_check`). Adjust weights, frames, and `actuator_delay_steps` (0–5) in `config/mpc_params.yaml`.

Tuned weights, multi-circle footprints (ICR skid-steer, Ackermann, USV, 3D quadrotor), CSV SysID, and C99/ROS 2 package exports are available at https://autotunempc.com/try.
