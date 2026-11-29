# AutoTuneMPC controller

Plant `UnicycleKinematicModel`, dt `0.1`, horizon `12`.
Engine commit `17d98531199c9bcbeb00091e19dfc12e438f265d`.

Offline-tuned controller export. Not a hardware safety loop.

## Weights

- Q: `[[14.0, 0.0, 0.0], [0.0, 14.0, 0.0], [0.0, 0.0, 6.0]]`
- R: `[[0.05, 0.0], [0.0, 0.03]]`
- Rd: `[[0.02, 0.0], [0.0, 0.015]]`
- Qf: `[[40.0, 0.0, 0.0], [0.0, 40.0, 0.0], [0.0, 0.0, 14.0]]`

## Field-readiness

No stress scorecard was attached to this export. POST /v1/certify and export again to include one.

## Build

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select autotunempc_sample
source install/setup.bash
ros2 launch autotunempc_sample mpc_controller.launch.py solver_backend:=sqp_rti codegen:=true control_rate_hz:=20
```

`colcon build` runs `scripts/compile_codegen.sh`, which writes a cached `lib` with `gcc -O3 -shared -fPIC`. `solver_backend:=sqp_rti` is the real-time SQP. `solver_backend:=ipopt codegen:=true` keeps IPOPT and uses the compiled oracle. `control_rate_hz` of 20 to 50 runs the control timer at that rate.

Offline smoke test, with no ROS graph:

```bash
python3 -m pytest test/test_smoke.py
```

`enable_stamped_cmd_vel` defaults to false and matches Nav2. false publishes one `geometry_msgs/msg/Twist` on `/cmd_vel`. true publishes one `geometry_msgs/msg/TwistStamped` instead, with `header.stamp` from the node clock and `header.frame_id` from `cmd_vel_frame_id` (default `base_link`). Humble keeps the default. Jazzy and Kilted can turn the stamped publisher on in `config/mpc_params.yaml`.

`actuator_delay_steps` is how many commands are already in flight (0 to 5, default 0). Before each solve the node rolls the measured state forward through that FIFO on the nominal plant. The buffer starts at zero and is cleared when /odom goes stale or the safe stop publishes zero velocity.
