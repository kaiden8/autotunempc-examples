#!/usr/bin/env python3
import math
import sys
import time
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, Float64MultiArray, String


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Tester(Node):
    def __init__(self) -> None:
        super().__init__("autotunempc_verifier")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.odom_seen = False
        self.pose = (0.0, 0.0, 0.0)
        self.twist = (0.0, 0.0)
        self.cmd = (0.0, 0.0)
        self.cmd_log = []
        self.plan_ok = None
        self.create_subscription(Odometry, "/odom", self._on_odom, qos)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.create_subscription(Bool, "/mpc/plan_ok", self._on_ok, 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.obs_pub = self.create_publisher(PoseArray, "/obstacles", 10)
        self.corridor_pub = self.create_publisher(Float64, "/mpc/corridor_half_width", 10)
        self.dist_pub = self.create_publisher(Float64MultiArray, "/sim_disturbance", 10)
        self.scenario_pub = self.create_publisher(String, "/mpc/scenario_name", 10)

    def _on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, math.atan2(siny_cosp, cosy_cosp))
        self.twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_seen = True

    def _on_cmd(self, msg: Twist) -> None:
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_log.append((time.monotonic(), self.cmd[0], self.cmd[1]))

    def _on_ok(self, msg: Bool) -> None:
        self.plan_ok = bool(msg.data)

    def spin_for(self, sec: float) -> None:
        deadline = time.monotonic() + sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_for_odom(self, timeout_s: float = 5.0) -> None:
        deadline = time.monotonic() + timeout_s
        while not self.odom_seen and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_scenario(self, label: str) -> None:
        msg = String()
        msg.data = str(label)
        for _ in range(2):
            self.scenario_pub.publish(msg)
            self.spin_for(0.02)

    def set_corridor(self, half_width: float = 0.0) -> None:
        msg = Float64()
        msg.data = float(half_width)
        for _ in range(3):
            self.corridor_pub.publish(msg)
            self.spin_for(0.03)

    def set_disturbance(self, scale_v: float = 1.0, scale_w: float = 1.0, drag_v: float = 0.0) -> None:
        msg = Float64MultiArray()
        msg.data = [float(scale_v), float(scale_w), float(drag_v)]
        for _ in range(3):
            self.dist_pub.publish(msg)
            self.spin_for(0.03)

    def set_obstacles(self, obs_world) -> None:
        msg = PoseArray()
        msg.header.frame_id = "odom"
        msg.header.stamp = self.get_clock().now().to_msg()
        for ox, oy, r in obs_world:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(ox), float(oy), float(r)
            p.orientation.w = 1.0
            msg.poses.append(p)
        for _ in range(3):
            self.obs_pub.publish(msg)
            self.spin_for(0.05)

    def wait_for_quiet(self, max_wait: float = 1.5) -> None:
        deadline = time.monotonic() + max_wait
        quiet_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if abs(self.twist[0]) < 0.03 and abs(self.twist[1]) < 0.05:
                quiet_since = quiet_since or time.monotonic()
                if time.monotonic() - quiet_since >= 0.25:
                    break
            else:
                quiet_since = None

    def run_goal(
        self,
        name: str,
        dx: float,
        dy: float,
        dth: float,
        obs_body=(),
        popup_body=None,
        popup_after_s: float = 1.2,
        scale_v: float = 1.0,
        scale_w: float = 1.0,
        drag_v: float = 0.0,
        corridor_half_width: float = 0.0,
        require_weave: bool = False,
        timeout_s: float = 18.0,
        expect_blocked: bool = False,
        label: str = "",
        demo_pause_s: float = 0.0,
    ) -> bool:
        self.wait_for_quiet(1.5)
        self.set_scenario(label or name)
        x0, y0, th0 = self.pose
        c, s = math.cos(th0), math.sin(th0)
        gx = x0 + c * dx - s * dy
        gy = y0 + s * dx + c * dy
        gth = wrap(th0 + dth)

        def to_world(items):
            return [(x0 + c * bx - s * by, y0 + s * bx + c * by, r) for bx, by, r in items]

        obs_w = to_world(obs_body)
        popup_w = to_world(popup_body) if popup_body else []
        all_obs = list(obs_w)
        self.set_corridor(corridor_half_width)
        self.set_obstacles(all_obs)
        self.set_disturbance(scale_v, scale_w, drag_v)
        self.spin_for(0.35)

        g = PoseStamped()
        g.header.stamp = self.get_clock().now().to_msg()
        g.header.frame_id = "odom"
        g.pose.position.x, g.pose.position.y = gx, gy
        g.pose.orientation.z, g.pose.orientation.w = math.sin(0.5 * gth), math.cos(0.5 * gth)
        self.plan_ok = None
        self.cmd_log.clear()
        self.goal_pub.publish(g)

        t0, settled_t, min_clr = time.monotonic(), None, float("inf")
        latched_at = None
        popup_injected = False
        trail = []
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = time.monotonic() - t0
            if popup_w and not popup_injected and elapsed >= popup_after_s:
                all_obs = list(obs_w) + list(popup_w)
                self.set_obstacles(all_obs)
                popup_injected = True
            x, y, th = self.pose
            trail.append((x, y))
            for ox, oy, r in all_obs:
                min_clr = min(min_clr, math.hypot(x - ox, y - oy) - r)
            if expect_blocked and self.plan_ok is False and latched_at is None:
                latched_at = time.monotonic()
            pos_e = math.hypot(gx - x, gy - y)
            yaw_e = abs(wrap(gth - th))
            if not expect_blocked and pos_e < 0.14 and yaw_e < 0.18 and abs(self.twist[0]) < 0.08 and abs(self.twist[1]) < 0.12:
                settled_t = time.monotonic() - t0
                break

        self.set_disturbance(1.0, 1.0, 0.0)
        self.set_corridor(0.0)

        pos_e = math.hypot(gx - self.pose[0], gy - self.pose[1])
        yaw_e = abs(wrap(gth - self.pose[2]))
        if expect_blocked and latched_at is not None:
            samples = [(v, w) for t, v, w in self.cmd_log if t >= latched_at + 0.15]
        else:
            samples = [(v, w) for _, v, w in self.cmd_log]
        vs = [v for v, _ in samples] or [0.0]
        ws = [w for _, w in samples] or [0.0]
        dv = max((abs(b - a) for a, b in zip(vs, vs[1:])), default=0.0)
        dw = max((abs(b - a) for a, b in zip(ws, ws[1:])), default=0.0)
        clr = f"{min_clr:.2f}m" if all_obs else "n/a"
        st = f"{settled_t:.2f}s" if settled_t else f">{timeout_s:.0f}s"
        weaved = True
        if require_weave and len(obs_body) >= 2 and trail:
            body_pts = [(c * (px - x0) + s * (py - y0), -s * (px - x0) + c * (py - y0)) for px, py in trail]
            signs = []
            for bx, by, _ in sorted(obs_body, key=lambda item: item[0]):
                nearest = min(body_pts, key=lambda pt: abs(pt[0] - bx))
                signs.append(1 if nearest[1] > by else -1)
            weaved = all(a * b < 0 for a, b in zip(signs, signs[1:]))
        if expect_blocked:
            ok = (latched_at is not None) and (self.plan_ok is False) and (len(samples) >= 5) and (max(abs(v) for v in vs) < 0.02) and (max(abs(w) for w in ws) < 0.02)
        else:
            ok = (settled_t is not None) and (pos_e < 0.14) and (yaw_e < 0.18) and (min_clr >= 0.0) and weaved
        tag = "PASS" if ok else "FAIL"
        weave_note = f" weave={weaved}" if require_weave else ""
        print(
            f"[{tag} {name:16s}] settle={st:6s} xy_err={pos_e:.3f}m yaw_err={math.degrees(yaw_e):5.1f}deg "
            f"max_v={max(vs):.2f} max_w={max(abs(w) for w in ws):.2f} max_dv={dv:.2f} max_dw={dw:.2f} clr={clr} plan_ok={self.plan_ok}{weave_note}"
        )
        if demo_pause_s > 0.0:
            self.spin_for(demo_pause_s)
        return ok


def main() -> None:
    demo = "--demo" in sys.argv[1:]
    pause = 1.2 if demo else 0.0
    rclpy.init()
    node = Tester()
    node.wait_for_odom()
    slalom_obs = [(1.25, -0.32, 0.28), (2.50, 0.32, 0.28), (3.75, -0.32, 0.28)]
    results = [
        node.run_goal("1_straight_2m",    2.0,  0.0,  0.0, label="1 / Straight 2 m", demo_pause_s=pause),
        node.run_goal("2_left_turn_90",   2.0,  1.5,  math.pi / 2, label="2 / 90-deg Curved Turn", demo_pause_s=pause),
        node.run_goal("3_obstacle_avoid", 3.0,  0.0,  0.0, obs_body=[(1.5, 0.0, 0.32)], timeout_s=20.0, label="3 / Obstacle Avoidance", demo_pause_s=pause),
        node.run_goal("4_blocked_goal",   2.0,  0.0,  0.0, obs_body=[(2.0, 0.0, 0.50)], timeout_s=4.0, expect_blocked=True, label="4 / Blocked Goal (Safe Stop)", demo_pause_s=pause),
        node.run_goal("5_slalom_3obs",    5.0,  0.0,  0.0, obs_body=slalom_obs, corridor_half_width=1.05, require_weave=True, timeout_s=24.0, label="5 / Bounded 3-Obstacle Slalom", demo_pause_s=pause),
        node.run_goal("6_popup_replan",   3.0,  0.0,  0.0, popup_body=[(2.0, 0.05, 0.30)], popup_after_s=0.7, timeout_s=22.0, label="6 / Mid-Run Popup Replan", demo_pause_s=pause),
        node.run_goal("7_uturn_180",      0.5,  1.4,  math.pi, timeout_s=22.0, label="7 / 180-deg U-Turn", demo_pause_s=pause),
        node.run_goal("8_slip_25pct",     2.0,  0.0,  0.0, scale_v=0.75, scale_w=0.85, timeout_s=18.0, label="8 / 25% Wheel Slip (Observer)", demo_pause_s=pause),
        node.run_goal("9_drag_0p15",      2.0,  0.0,  0.0, drag_v=0.15, timeout_s=18.0, label="9 / 0.15 m/s Rolling Drag (Observer)", demo_pause_s=pause),
    ]
    node.set_obstacles([])
    node.set_scenario("DEMO COMPLETE (9/9 PASS)" if all(results) else "DEMO COMPLETE")
    node.spin_for(0.5 if demo else 0.2)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
