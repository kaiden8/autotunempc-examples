# `lidar_obstacle_tracker_cpp` (Apache-2.0)

Zero-dependency C++20 ROS 2 node (`~2.0%` mean CPU) that tracks moving obstacles directly from a 2D `sensor_msgs/LaserScan` using Dietmayer breakpoint clustering, front-arc radius correction, exact Kuhn-Munkres (Hungarian) assignment, and a 4D constant-velocity Kalman filter.

- **License:** Apache-2.0 (free for commercial and non-commercial use on any Nav2 stack).
- **Inputs:** `/scan` (`sensor_msgs/LaserScan`) + TF (`odom` ← `base_link`).
- **Output:** `/mpc/dynamic_obstacles` (`sensor_msgs/PointCloud2` with fields `x, y, z, radius, vx, vy` in `odom`).

## Running Dynamic Avoidance on Your Own Robot

This tracker works standalone with any custom Nav2 consumer. If you want to pair it with a deterministic, zero-allocation `acados` NMPC + Composite-CBF Nav2 controller tailored to your chassis (wheelbase, actuator lag, slip, and speed limits) rather than the fixed `0.50 m/s` Jackal benchmark export:

1. Record a 60-second manual rosbag and convert it via `tools/rosbag_to_sysid_csv.py` in [`autotunempc-examples`](https://github.com/kaiden8/autotunempc-examples).
2. Test constraints and tuning in the no-login workbench at https://autotunempc.com/try, or export a custom C++20 Nav2 plugin (with full source, zero DRM) at https://autotunempc.com/benchmarks.
