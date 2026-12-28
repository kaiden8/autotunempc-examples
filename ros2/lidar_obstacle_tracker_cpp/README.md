# `lidar_obstacle_tracker_cpp`

C++17 2D LiDAR tracker. The ROS-free core lives in `LidarObstacleTrackerCore`. The ROS 2 node is a thin wrapper around that core.

- **Inputs:** `/scan` (`sensor_msgs/LaserScan`), TF (`odom` ← `base_link`, `base_link` ← `laser_link`), and `/odometry/filtered` twist for optional scan deskew.
- **Outputs:** `/mpc/dynamic_obstacles` (`sensor_msgs/PointCloud2` with fields `x, y, z, radius, vx, vy` in `odom`) and `/scan_static` (`sensor_msgs/LaserScan` with the rays of published movers set to `inf`).
- **Parameters:** `self_mask_x`, `self_mask_y`, `enable_scan_deskew`, `move_prob_thresh`, `leg_merge_dist_m`, `static_mask_pad_m`.

The core applies the full 3D quaternion rotation, so a 180 deg LiDAR roll is preserved. Tracking runs a static and a constant-velocity filter side by side, weighted by likelihood, with Hungarian assignment and leg-pair merging.

Standalone build (no ROS required):

```bash
cmake -S . -B build_standalone -DCMAKE_BUILD_TYPE=Release
cmake --build build_standalone -j
./build_standalone/test_tracker_core
```

The controller still consumes only moving tracks on `/mpc/dynamic_obstacles`. Stopped obstacles remain in `/scan_static`.
