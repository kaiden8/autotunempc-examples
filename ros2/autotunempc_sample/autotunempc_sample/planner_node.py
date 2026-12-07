"""Receding-horizon planner. Its timer is a separate process from the MPC node."""

from __future__ import annotations

import numpy as np


def main():
    import math
    import rclpy
    import rclpy.node
    from geometry_msgs.msg import Point, PoseArray, PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from std_msgs.msg import Bool, Float64, Float64MultiArray
    try:
        from visualization_msgs.msg import Marker, MarkerArray
    except Exception:
        Marker = None
        MarkerArray = None

    from autotunempc_sample.mpc_node import (
        HOVER_SAFE,
        N_SAFE,
        NX,
        SAFE_CORRIDORS,
        SAFE_DIM,
        _sensor_data_qos,
        _stamp_seconds,
        horizon,
    )
    from autotunempc_sample.planner.replanner import ReplanLoop
    from autotunempc_sample.planner_runtime import (
        disks_from_costmap,
        make_plant,
        obstacles_from_poses,
        pack_corridors,
        reference_from_pose,
    )
    try:
        from autotunempc_sample.planner.collision import footprint_for
    except Exception:
        footprint_for = None

    def _clip_halfspace_poly(a_mat, b_vec, center, box_half=1.65):
        """Exact 2D convex polygon for {x : A x <= b} intersected with a local display box."""

        cx, cy = float(center[0]), float(center[1])
        h = float(box_half)
        poly = [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]
        for row, rhs in zip(a_mat, b_vec):
            ax = float(row[0])
            ay = float(row[1]) if len(row) > 1 else 0.0
            rhs_val = float(rhs)
            if math.hypot(ax, ay) < 1.0e-6 or rhs_val > 1.0e4:
                continue
            out = []
            count = len(poly)
            if count < 3:
                return []
            for i in range(count):
                p1 = poly[i]
                p2 = poly[(i + 1) % count]
                v1 = ax * p1[0] + ay * p1[1] - rhs_val
                v2 = ax * p2[0] + ay * p2[1] - rhs_val
                in1 = v1 <= 1.0e-9
                in2 = v2 <= 1.0e-9
                if in1 and in2:
                    out.append(p2)
                elif in1 and not in2:
                    denom = v1 - v2
                    t = v1 / denom if abs(denom) > 1.0e-12 else 0.0
                    out.append((p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1])))
                elif not in1 and in2:
                    denom = v1 - v2
                    t = v1 / denom if abs(denom) > 1.0e-12 else 0.0
                    out.append((p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1])))
                    out.append(p2)
            poly = out
            if len(poly) < 3:
                return []
        return poly

    class PlannerNode(rclpy.node.Node):
        """2 to 5 Hz replanning. A slow search never runs on the control timer."""

        def __init__(self):
            super().__init__("planner")
            self.declare_parameter("replan_period_s", 0.25)
            self.declare_parameter("replan_tube_m", 0.55)
            self.declare_parameter("odom_topic", "/odom")
            self.declare_parameter("odom_qos", "sensor_data")
            self.declare_parameter("goal_topic", "/goal_pose")
            self.declare_parameter("obstacle_topic", "/obstacles")
            self.declare_parameter("costmap_topic", "")
            self.declare_parameter("planned_path_topic", "/mpc/planned_path")
            self.declare_parameter("corridor_topic", "/mpc/corridors")
            self.declare_parameter("corridor_width_topic", "/mpc/corridor_half_width")
            self.declare_parameter("corridor_half_width", 0.0)
            self.declare_parameter("plan_ok_topic", "/mpc/plan_ok")
            self.declare_parameter("obstacle_markers_topic", "/mpc/obstacles_markers")
            self.declare_parameter("corridor_markers_topic", "/mpc/corridor_markers")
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
            self._goal_start = None
            self._seen = None
            self._obstacles = []
            self._prev_obs_count = 0
            self._prev_lane_active = False
            raw_chw = float(self.get_parameter("corridor_half_width").value)
            self._corridor_half_width = raw_chw if raw_chw > 0.0 else None
            self._inflation_m = 0.25
            if footprint_for is not None:
                try:
                    self._inflation_m = float(footprint_for(make_plant()).inflation_m)
                except Exception:
                    pass
            self._busy = False
            self._buffer = None
            try:
                import tf2_ros

                self._buffer = tf2_ros.Buffer()
                self._listener = tf2_ros.TransformListener(self._buffer, self)
            except Exception:
                self._buffer = None
            self.create_subscription(
                Odometry,
                str(self.get_parameter("odom_topic").value),
                self._on_odom,
                _sensor_data_qos(self.get_parameter("odom_qos").value),
            )
            self.create_subscription(PoseStamped, str(self.get_parameter("goal_topic").value), self._on_goal, 10)
            self.create_subscription(PoseArray, str(self.get_parameter("obstacle_topic").value), self._on_obstacles, 10)
            self.create_subscription(Float64, str(self.get_parameter("corridor_width_topic").value), self._on_corridor_width, 10)
            costmap = str(self.get_parameter("costmap_topic").value or "")
            if costmap:
                self.create_subscription(OccupancyGrid, costmap, self._on_costmap, 10)
            self._path_pub = self.create_publisher(Path, str(self.get_parameter("planned_path_topic").value), 10)
            self._corridor_pub = self.create_publisher(
                Float64MultiArray, str(self.get_parameter("corridor_topic").value), 10
            )
            self._ok_pub = self.create_publisher(Bool, str(self.get_parameter("plan_ok_topic").value), 10)
            self._marker_pub = (
                self.create_publisher(MarkerArray, str(self.get_parameter("obstacle_markers_topic").value), 10)
                if MarkerArray is not None
                else None
            )
            self._corridor_marker_pub = (
                self.create_publisher(MarkerArray, str(self.get_parameter("corridor_markers_topic").value), 10)
                if MarkerArray is not None
                else None
            )
            self.create_timer(period, self._on_timer)

        def _on_odom(self, msg):
            px = float(msg.pose.pose.position.x)
            py = float(msg.pose.pose.position.y)
            if not (math.isfinite(px) and math.isfinite(py)):
                self.get_logger().warning("planner rejected non-finite /odom position", throttle_duration_sec=1.0)
                return
            if HOVER_SAFE and NX >= 6:
                vals = [
                    px,
                    py,
                    float(msg.pose.pose.position.z),
                    float(msg.twist.twist.linear.x),
                    float(msg.twist.twist.linear.y),
                    float(msg.twist.twist.linear.z),
                ]
                if not all(math.isfinite(v) for v in vals):
                    self.get_logger().warning("planner rejected non-finite /odom sample", throttle_duration_sec=1.0)
                    return
                for idx, val in enumerate(vals):
                    self._state[idx] = val
            else:
                if NX >= 3:
                    yaw = _yaw(msg.pose.pose.orientation)
                    if not math.isfinite(yaw):
                        self.get_logger().warning("planner rejected invalid /odom quaternion", throttle_duration_sec=1.0)
                        return
                    self._state[2] = yaw
                if NX >= 1:
                    self._state[0] = px
                if NX >= 2:
                    self._state[1] = py
            stamped = _stamp_seconds(msg.header.stamp)
            self._seen = stamped if stamped > 0.0 else (self.get_clock().now().nanoseconds * 1.0e-9)

        def _lookup_into_odom(self, frame_id):
            from autotunempc_sample.planner_runtime import try_lookup_planar

            target = str(self.get_parameter("odom_frame").value) or "odom"
            source = str(frame_id or "").strip()
            if not source or source == target:
                return True, None
            delta = try_lookup_planar(
                self._buffer,
                target,
                source,
                self.get_clock().now(),
                float(self.get_parameter("transform_tolerance").value),
            )
            if delta is None:
                self.get_logger().warning(
                    "TF %s -> %s unavailable; rejecting message" % (source, target),
                    throttle_duration_sec=1.0,
                )
                return False, None
            return True, delta

        def _into_odom(self, x, y, yaw, frame_id):
            from autotunempc_sample.planner_runtime import apply_planar

            ok, delta = self._lookup_into_odom(frame_id)
            if not ok:
                return False, float(x), float(y), float(yaw)
            if delta is None:
                return True, float(x), float(y), float(yaw)
            moved_x, moved_y, moved_yaw = apply_planar(float(x), float(y), float(yaw), delta)
            return True, moved_x, moved_y, moved_yaw

        def _clear_visuals(self):
            empty = Path()
            empty.header.stamp = self.get_clock().now().to_msg()
            empty.header.frame_id = str(self.get_parameter("odom_frame").value) or "odom"
            self._path_pub.publish(empty)
            self._publish_corridor_markers(None, [])

        def _on_goal(self, msg):
            px = float(msg.pose.position.x)
            py = float(msg.pose.position.y)
            goal_yaw = _yaw(msg.pose.orientation)
            if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(goal_yaw)):
                self.get_logger().warning("planner rejected non-finite /goal_pose", throttle_duration_sec=1.0)
                return
            frame = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            ok, x, y, yaw = self._into_odom(px, py, goal_yaw, frame)
            if not ok:
                return
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.orientation.x = 0.0
            msg.pose.orientation.y = 0.0
            msg.pose.orientation.z = float(math.sin(0.5 * yaw))
            msg.pose.orientation.w = float(math.cos(0.5 * yaw))
            self._goal = reference_from_pose(self._state, msg.pose)
            self._goal_start = np.array(self._state, dtype=float, copy=True)
            self._loop.tail = None
            self._clear_visuals()
            self._publish_obstacle_markers()
            if self._seen is not None and not self._busy:
                self._on_timer()

        def _publish_obstacle_markers(self):
            if self._marker_pub is None or Marker is None or MarkerArray is None:
                return
            array = MarkerArray()
            stamp = self.get_clock().now().to_msg()
            frame = str(self.get_parameter("odom_frame").value) or "odom"
            tail = self._loop.tail
            inflation = float(getattr(tail, "inflation_m", 0.0) or 0.0) if tail is not None else 0.0
            if inflation <= 0.0:
                inflation = float(self._inflation_m)
            obs_list = list(self._obstacles or [])
            for idx, item in enumerate(obs_list):
                radius = float(item.get("radius", 0.3))
                if radius <= 0.0:
                    radius = 0.3
                ox = float(item.get("x", 0.0))
                oy = float(item.get("y", 0.0))
                marker = Marker()
                marker.header.frame_id = frame
                marker.header.stamp = stamp
                marker.ns = "obstacles"
                marker.id = int(idx)
                marker.type = Marker.CYLINDER
                marker.action = Marker.ADD
                marker.pose.position.x = ox
                marker.pose.position.y = oy
                marker.pose.position.z = 0.275
                marker.pose.orientation.w = 1.0
                marker.scale.x = 2.0 * radius
                marker.scale.y = 2.0 * radius
                marker.scale.z = 0.55
                marker.color.r = 0.92
                marker.color.g = 0.18
                marker.color.b = 0.22
                marker.color.a = 0.92
                array.markers.append(marker)
                # Translucent inflated safety halo matching planner/corridor buffer.
                r_inf = radius + inflation
                halo = Marker()
                halo.header.frame_id = frame
                halo.header.stamp = stamp
                halo.ns = "obstacle_halos"
                halo.id = int(idx)
                halo.type = Marker.CYLINDER
                halo.action = Marker.ADD
                halo.pose.position.x = ox
                halo.pose.position.y = oy
                halo.pose.position.z = 0.012
                halo.pose.orientation.w = 1.0
                halo.scale.x = 2.0 * r_inf
                halo.scale.y = 2.0 * r_inf
                halo.scale.z = 0.024
                halo.color.r = 1.0
                halo.color.g = 0.38
                halo.color.b = 0.18
                halo.color.a = 0.22
                array.markers.append(halo)
                ring = Marker()
                ring.header.frame_id = frame
                ring.header.stamp = stamp
                ring.ns = "obstacle_halo_rings"
                ring.id = int(idx)
                ring.type = Marker.LINE_STRIP
                ring.action = Marker.ADD
                ring.pose.orientation.w = 1.0
                ring.scale.x = 0.024
                ring.color.r = 1.0
                ring.color.g = 0.48
                ring.color.b = 0.24
                ring.color.a = 0.65
                n_seg = 32
                for k in range(n_seg + 1):
                    ang = 2.0 * math.pi * (k / float(n_seg))
                    pt = Point()
                    pt.x = ox + r_inf * math.cos(ang)
                    pt.y = oy + r_inf * math.sin(ang)
                    pt.z = 0.028
                    ring.points.append(pt)
                array.markers.append(ring)
            # Remove only vanished obstacle IDs (avoids DELETEALL flicker).
            for stale_idx in range(len(obs_list), int(self._prev_obs_count)):
                for ns in ("obstacles", "obstacle_halos", "obstacle_halo_rings"):
                    rem = Marker()
                    rem.header.frame_id = frame
                    rem.header.stamp = stamp
                    rem.ns = ns
                    rem.id = int(stale_idx)
                    rem.action = Marker.DELETE
                    array.markers.append(rem)
            self._prev_obs_count = len(obs_list)
            # Optional bounded-lane corridor walls (e.g. bounded slalom).
            lane_active = (
                self._corridor_half_width is not None
                and self._corridor_half_width > 0.0
                and self._goal is not None
                and self._goal_start is not None
                and NX >= 2
            )
            if lane_active:
                heading = float(self._goal[2]) if NX >= 3 else math.atan2(
                    float(self._goal[1] - self._goal_start[1]),
                    float(self._goal[0] - self._goal_start[0]),
                )
                fwd = np.array([math.cos(heading), math.sin(heading)])
                side = np.array([-math.sin(heading), math.cos(heading)])
                origin = np.asarray(self._goal[:2], dtype=float)
                p0_rel = np.asarray(self._goal_start[:2], dtype=float) - origin
                lo_s = min(0.0, float(np.dot(p0_rel, fwd))) - 0.55
                hi_s = max(0.0, float(np.dot(p0_rel, fwd))) + 0.55
                half_w = float(self._corridor_half_width)
                for wall_idx, sign in enumerate((-1.0, 1.0)):
                    wall = Marker()
                    wall.header.frame_id = frame
                    wall.header.stamp = stamp
                    wall.ns = "lane_bounds"
                    wall.id = int(wall_idx)
                    wall.type = Marker.LINE_STRIP
                    wall.action = Marker.ADD
                    wall.pose.orientation.w = 1.0
                    wall.scale.x = 0.04
                    wall.color.r = 0.95
                    wall.color.g = 0.85
                    wall.color.b = 0.42
                    wall.color.a = 0.65
                    for s_val in (lo_s, hi_s):
                        xy = origin + s_val * fwd + sign * half_w * side
                        pt = Point()
                        pt.x = float(xy[0])
                        pt.y = float(xy[1])
                        pt.z = 0.032
                        wall.points.append(pt)
                    array.markers.append(wall)
            elif self._prev_lane_active:
                for wall_idx in (0, 1):
                    rem = Marker()
                    rem.header.frame_id = frame
                    rem.header.stamp = stamp
                    rem.ns = "lane_bounds"
                    rem.id = int(wall_idx)
                    rem.action = Marker.DELETE
                    array.markers.append(rem)
            self._prev_lane_active = bool(lane_active)
            if array.markers:
                self._marker_pub.publish(array)

        def _on_obstacles(self, msg):
            from autotunempc_sample.planner_runtime import apply_obstacle_hook, apply_planar

            frame = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            ok, delta = self._lookup_into_odom(frame)
            if not ok:
                return
            items = obstacles_from_poses(msg.poses)
            if delta is not None:
                c_y, s_y = math.cos(float(delta[2])), math.sin(float(delta[2]))
                transformed = []
                for item in items:
                    copy_item = dict(item)
                    ox, oy, _ = apply_planar(float(item.get("x", 0.0)), float(item.get("y", 0.0)), 0.0, delta)
                    copy_item["x"] = ox
                    copy_item["y"] = oy
                    if "vx" in item or "vy" in item:
                        vx = float(item.get("vx", 0.0))
                        vy = float(item.get("vy", 0.0))
                        copy_item["vx"] = c_y * vx - s_y * vy
                        copy_item["vy"] = s_y * vx + c_y * vy
                    transformed.append(copy_item)
                items = transformed
            self._obstacles = apply_obstacle_hook(items, msg)
            self._publish_obstacle_markers()
            if self._goal is not None and self._seen is not None and not self._busy:
                self._on_timer()

        def _on_corridor_width(self, msg):
            width = float(msg.data)
            updated = width if width > 0.0 else None
            if updated != self._corridor_half_width:
                self._corridor_half_width = updated
                self._loop.tail = None
                self._publish_obstacle_markers()

        def _on_costmap(self, msg):
            from autotunempc_sample.planner_runtime import apply_obstacle_hook, apply_planar

            info = msg.info
            frame = str(getattr(getattr(msg, "header", None), "frame_id", "") or "")
            ok, delta = self._lookup_into_odom(frame)
            if not ok:
                return
            origin_yaw = _yaw(info.origin.orientation)
            if not math.isfinite(origin_yaw):
                origin_yaw = 0.0
            local_disks = disks_from_costmap(
                list(msg.data),
                info.width,
                info.height,
                info.resolution,
                0.0,
                0.0,
            )
            disks = []
            origin_delta = (float(info.origin.position.x), float(info.origin.position.y), float(origin_yaw))
            for item in local_disks:
                wx, wy, _ = apply_planar(item["x"], item["y"], 0.0, origin_delta)
                if delta is not None:
                    wx, wy, _ = apply_planar(wx, wy, 0.0, delta)
                disks.append({"x": wx, "y": wy, "radius": item["radius"]})
            self._obstacles = apply_obstacle_hook(disks, msg)
            self._publish_obstacle_markers()

        def _publish_path(self, states):
            message = Path()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = str(self.get_parameter("odom_frame").value) or "odom"
            for row in np.asarray(states, dtype=float):
                pose = PoseStamped()
                pose.header = message.header
                pose.pose.position.x = float(row[0]) if len(row) > 0 else 0.0
                pose.pose.position.y = float(row[1]) if len(row) > 1 else 0.0
                if HOVER_SAFE and len(row) > 2:
                    pose.pose.position.z = float(row[2])
                    pose.pose.orientation.w = 1.0
                elif len(row) > 2:
                    yaw = float(row[2])
                    pose.pose.orientation.z = float(np.sin(0.5 * yaw))
                    pose.pose.orientation.w = float(np.cos(0.5 * yaw))
                else:
                    pose.pose.orientation.w = 1.0
                message.poses.append(pose)
            self._path_pub.publish(message)

        def _progress_step(self):
            tail = self._loop.tail
            if tail is None or tail.X_ref is None or len(tail.X_ref) == 0:
                return 0
            rows = np.asarray(tail.X_ref, dtype=float)
            width = 3 if (HOVER_SAFE and rows.shape[1] >= 3 and len(self._state) >= 3) else min(2, rows.shape[1], len(self._state))
            deltas = rows[:, :width] - np.asarray(self._state[:width], dtype=float)
            return int(np.argmin(np.sum(deltas * deltas, axis=1)))

        def _publish_corridor_markers(self, flat, samples):
            if (
                self._corridor_marker_pub is None
                or Marker is None
                or MarkerArray is None
                or not SAFE_CORRIDORS
                or HOVER_SAFE
                or int(SAFE_DIM) < 2
            ):
                return
            array = MarkerArray()
            stamp = self.get_clock().now().to_msg()
            frame = str(self.get_parameter("odom_frame").value) or "odom"
            slots = [0, max(1, int(horizon) // 2), int(horizon)]
            valid = False
            if flat is not None:
                values = np.asarray(flat, dtype=float)
                a_count = int(N_SAFE) * int(SAFE_DIM) * (int(horizon) + 1)
                b_count = int(N_SAFE) * (int(horizon) + 1)
                if values.size >= a_count + b_count and np.all(np.isfinite(values[: a_count + b_count])):
                    a_all = values[:a_count].reshape((int(N_SAFE) * int(SAFE_DIM), int(horizon) + 1), order="F")
                    b_all = values[a_count : a_count + b_count].reshape((int(N_SAFE), int(horizon) + 1), order="F")
                    valid = True
            for slot_id, stage in enumerate(slots):
                poly = []
                if valid and stage < len(samples):
                    a_stage = a_all[:, stage].reshape((int(N_SAFE), int(SAFE_DIM)), order="F")
                    b_stage = b_all[:, stage]
                    poly = _clip_halfspace_poly(a_stage, b_stage, samples[stage][:2], box_half=1.45)
                if len(poly) < 3:
                    for ns in ("safe_corridors_fill", "safe_corridors_edge"):
                        rem = Marker()
                        rem.header.frame_id = frame
                        rem.header.stamp = stamp
                        rem.ns = ns
                        rem.id = int(slot_id)
                        rem.action = Marker.DELETE
                        array.markers.append(rem)
                    continue
                fade = 1.0 - 0.35 * (slot_id / float(max(len(slots) - 1, 1)))
                z_fill = 0.014 + 0.002 * slot_id
                fill = Marker()
                fill.header.frame_id = frame
                fill.header.stamp = stamp
                fill.ns = "safe_corridors_fill"
                fill.id = int(slot_id)
                fill.type = Marker.TRIANGLE_LIST
                fill.action = Marker.ADD
                fill.pose.orientation.w = 1.0
                fill.scale.x = 1.0
                fill.scale.y = 1.0
                fill.scale.z = 1.0
                fill.color.r = 0.06
                fill.color.g = 0.88
                fill.color.b = 0.72
                fill.color.a = float(0.15 * fade)
                p0 = poly[0]
                for k in range(1, len(poly) - 1):
                    for vx, vy in (p0, poly[k], poly[k + 1]):
                        pt = Point()
                        pt.x = float(vx)
                        pt.y = float(vy)
                        pt.z = z_fill
                        fill.points.append(pt)
                array.markers.append(fill)
                edge = Marker()
                edge.header.frame_id = frame
                edge.header.stamp = stamp
                edge.ns = "safe_corridors_edge"
                edge.id = int(slot_id)
                edge.type = Marker.LINE_STRIP
                edge.action = Marker.ADD
                edge.pose.orientation.w = 1.0
                edge.scale.x = 0.020
                edge.color.r = 0.16
                edge.color.g = 0.96
                edge.color.b = 0.82
                edge.color.a = float(0.62 * fade)
                for vx, vy in list(poly) + [poly[0]]:
                    pt = Point()
                    pt.x = float(vx)
                    pt.y = float(vy)
                    pt.z = z_fill + 0.003
                    edge.points.append(pt)
                array.markers.append(edge)
            self._corridor_marker_pub.publish(array)

        def _publish_corridors(self, result, step):
            samples = [self._loop.reference_at(int(step) + offset) for offset in range(int(horizon) + 1)]
            flat = pack_corridors(result, samples, self._obstacles)
            if flat is not None:
                message = Float64MultiArray()
                message.data = [float(value) for value in flat]
                self._corridor_pub.publish(message)
            self._publish_corridor_markers(flat, samples)

        def _on_timer(self):
            if self._busy or self._goal is None or self._seen is None:
                return
            now = self.get_clock().now().nanoseconds * 1.0e-9
            if (now - self._seen) > self._limit:
                return
            self._busy = True
            try:
                step = self._progress_step()
                tail = self._loop.tail
                inflation = float(getattr(tail, "inflation_m", 0.0)) if tail is not None else 0.0
                if not self._loop.should_replan(now, self._state, step, self._obstacles, inflation, float(make_plant().dt)):
                    if tail is not None and tail.feasible:
                        self._publish_corridors(tail, step)
                    return
                result = self._loop.replan(
                    make_plant(),
                    self._state,
                    self._goal,
                    self._obstacles,
                    step,
                    corridor_half_width=self._corridor_half_width,
                    max_steps=140,
                    deadline_s=1.0,
                )
                ok = Bool()
                if result.feasible:
                    self._publish_path(result.X_ref)
                    self._publish_corridors(result, 0)
                    ok.data = True
                else:
                    ok.data = self._loop.tail is not None and not self._loop.blocked
                    if ok.data:
                        self._publish_corridors(self._loop.tail, step)
                    else:
                        self._clear_visuals()
                    self.get_logger().warning("replan failed: %s" % (result.reason or "infeasible"), throttle_duration_sec=1.0)
                self._ok_pub.publish(ok)
            finally:
                self._busy = False

    def _yaw(quat):
        m = __import__("math")
        qx, qy, qz, qw = float(quat.x), float(quat.y), float(quat.z), float(quat.w)
        norm_sq = qx * qx + qy * qy + qz * qz + qw * qw
        if not m.isfinite(norm_sq) or norm_sq < 1.0e-6:
            return m.nan
        return m.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )

    rclpy.init()
    node = PlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
