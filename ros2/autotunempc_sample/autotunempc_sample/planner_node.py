"""Receding-horizon planner. Its timer is a separate process from the MPC node."""

from __future__ import annotations

import numpy as np


def main():
    import rclpy
    import rclpy.node
    from geometry_msgs.msg import PoseArray, PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from std_msgs.msg import Bool, Float64MultiArray

    from autotunempc_sample.mpc_node import HOVER_SAFE, NX, horizon
    from autotunempc_sample.planner.replanner import ReplanLoop
    from autotunempc_sample.planner_runtime import (
        disks_from_costmap,
        make_plant,
        obstacles_from_poses,
        pack_corridors,
        reference_from_pose,
    )

    class PlannerNode(rclpy.node.Node):
        """2 to 5 Hz replanning. A slow search never runs on the control timer."""

        def __init__(self):
            super().__init__("planner")
            self.declare_parameter("replan_period_s", 0.25)
            self.declare_parameter("replan_tube_m", 0.55)
            self.declare_parameter("odom_topic", "/odom")
            self.declare_parameter("goal_topic", "/goal_pose")
            self.declare_parameter("obstacle_topic", "/obstacles")
            self.declare_parameter("costmap_topic", "")
            self.declare_parameter("planned_path_topic", "/mpc/planned_path")
            self.declare_parameter("corridor_topic", "/mpc/corridors")
            self.declare_parameter("plan_ok_topic", "/mpc/plan_ok")
            self.declare_parameter("odom_timeout_s", 0.5)
            self.declare_parameter("global_frame", "map")
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("transform_tolerance", 0.2)
            if not self.has_parameter("use_sim_time"):
                self.declare_parameter("use_sim_time", False)
            period = float(self.get_parameter("replan_period_s").value)
            period = min(0.5, max(0.2, period))
            self._tube = float(self.get_parameter("replan_tube_m").value)
            self._limit = float(self.get_parameter("odom_timeout_s").value)
            self._loop = ReplanLoop(tube_radius_m=self._tube, min_period_s=0.0)
            self._state = np.zeros(NX)
            self._goal = None
            self._seen = None
            self._obstacles = []
            self._busy = False
            self._buffer = None
            try:
                import tf2_ros

                self._buffer = tf2_ros.Buffer()
                self._listener = tf2_ros.TransformListener(self._buffer, self)
            except Exception:
                self._buffer = None
            self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10)
            self.create_subscription(PoseStamped, str(self.get_parameter("goal_topic").value), self._on_goal, 10)
            self.create_subscription(PoseArray, str(self.get_parameter("obstacle_topic").value), self._on_obstacles, 10)
            costmap = str(self.get_parameter("costmap_topic").value or "")
            if costmap:
                self.create_subscription(OccupancyGrid, costmap, self._on_costmap, 10)
            self._path_pub = self.create_publisher(Path, str(self.get_parameter("planned_path_topic").value), 10)
            self._corridor_pub = self.create_publisher(
                Float64MultiArray, str(self.get_parameter("corridor_topic").value), 10
            )
            self._ok_pub = self.create_publisher(Bool, str(self.get_parameter("plan_ok_topic").value), 10)
            self.create_timer(period, self._on_timer)

        def _on_odom(self, msg):
            self._seen = self.get_clock().now().nanoseconds * 1.0e-9
            if NX >= 1:
                self._state[0] = float(msg.pose.pose.position.x)
            if NX >= 2:
                self._state[1] = float(msg.pose.pose.position.y)
            if HOVER_SAFE and NX >= 6:
                self._state[2] = float(msg.pose.pose.position.z)
                self._state[3] = float(msg.twist.twist.linear.x)
                self._state[4] = float(msg.twist.twist.linear.y)
                self._state[5] = float(msg.twist.twist.linear.z)
            elif NX >= 3:
                self._state[2] = _yaw(msg.pose.pose.orientation)

        def _into_odom(self, x, y, frame_id):
            from autotunempc_sample.planner_runtime import try_lookup_planar, apply_planar

            target = str(self.get_parameter("odom_frame").value) or "odom"
            source = str(frame_id or "")
            if not source or source == target:
                return float(x), float(y)
            delta = try_lookup_planar(
                self._buffer,
                target,
                source,
                self.get_clock().now(),
                float(self.get_parameter("transform_tolerance").value),
            )
            if delta is None:
                return float(x), float(y)
            moved_x, moved_y, _yaw = apply_planar(float(x), float(y), 0.0, delta)
            return moved_x, moved_y

        def _on_goal(self, msg):
            frame = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            x, y = self._into_odom(msg.pose.position.x, msg.pose.position.y, frame)
            msg.pose.position.x = x
            msg.pose.position.y = y
            self._goal = reference_from_pose(self._state, msg.pose)
            self._loop.tail = None

        def _on_obstacles(self, msg):
            from autotunempc_sample.planner_runtime import apply_obstacle_hook

            self._obstacles = apply_obstacle_hook(obstacles_from_poses(msg.poses), msg)

        def _on_costmap(self, msg):
            from autotunempc_sample.planner_runtime import apply_obstacle_hook

            info = msg.info
            frame = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            origin_x, origin_y = self._into_odom(info.origin.position.x, info.origin.position.y, frame)
            disks = disks_from_costmap(
                list(msg.data),
                info.width,
                info.height,
                info.resolution,
                origin_x,
                origin_y,
            )
            self._obstacles = apply_obstacle_hook(disks, msg)

        def _publish_path(self, states):
            message = Path()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "odom"
            for row in np.asarray(states, dtype=float):
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x = float(row[0]) if len(row) > 0 else 0.0
                pose.pose.position.y = float(row[1]) if len(row) > 1 else 0.0
                if len(row) > 2:
                    pose.pose.position.z = float(row[2])
                pose.pose.orientation.w = 1.0
                message.poses.append(pose)
            self._path_pub.publish(message)

        def _on_timer(self):
            if self._busy or self._goal is None or self._seen is None:
                return
            now = self.get_clock().now().nanoseconds * 1.0e-9
            if (now - self._seen) > self._limit:
                return
            self._busy = True
            try:
                if not self._loop.should_replan(now, self._state, 0, self._obstacles, 0.0):
                    return
                result = self._loop.replan(
                    make_plant(),
                    self._state,
                    self._goal,
                    self._obstacles,
                    0,
                    max_steps=80,
                    deadline_s=1.0,
                )
                ok = Bool()
                if result.feasible:
                    self._publish_path(result.X_ref)
                    samples = [self._loop.reference_at(offset) for offset in range(int(horizon) + 1)]
                    flat = pack_corridors(result, samples, self._obstacles)
                    if flat is not None:
                        message = Float64MultiArray()
                        message.data = [float(value) for value in flat]
                        self._corridor_pub.publish(message)
                    ok.data = True
                else:
                    ok.data = self._loop.tail is not None and not self._loop.blocked
                    self.get_logger().warning("replan failed: %s" % (result.reason or "infeasible"))
                self._ok_pub.publish(ok)
            finally:
                self._busy = False

    def _yaw(quat):
        return __import__("math").atan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z),
        )

    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
