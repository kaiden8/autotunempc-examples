import math, sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

def wrap(a): return math.atan2(math.sin(a), math.cos(a))
def yaw_of(q): return math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

class Tester(Node):
    def __init__(self):
        super().__init__('mpc_verifier')
        self.pose = None
        self.cmd = (0.0, 0.0)
        self.plan_ok = None
        self.cmd_log = []
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd, 10)
        self.create_subscription(Bool, '/mpc/plan_ok', self._ok, 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.obs_pub = self.create_publisher(PoseArray, '/obstacles', 10)

    def _odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)
        self.cmd_log.append((time.monotonic(), m.linear.x, m.angular.z))

    def _ok(self, m): self.plan_ok = bool(m.data)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_obstacles(self, items):
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        for x, y, r in items:
            p = Pose()
            p.position.x, p.position.y, p.position.z = float(x), float(y), float(r)
            p.orientation.w = 1.0
            msg.poses.append(p)
        self.obs_pub.publish(msg)

    def run_goal(self, name, dx_body, dy_body, dyaw, obs_body=(), timeout_s=15.0):
        wait_end = time.monotonic() + 3.0
        while self.pose is None and time.monotonic() < wait_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.pose is None:
            print("ERROR: No /odom received. Make sure python3 ros2/sim/fake_sim.py is running.")
            sys.exit(1)

        x0, y0, th0 = self.pose
        c, s = math.cos(th0), math.sin(th0)
        gx, gy, gth = x0 + c*dx_body - s*dy_body, y0 + s*dx_body + c*dy_body, wrap(th0 + dyaw)
        obs_w = [(x0 + c*ox - s*oy, y0 + s*ox + c*oy, r) for ox, oy, r in obs_body]
        self.set_obstacles(obs_w)
        self.spin_for(0.35)

        g = PoseStamped()
        g.header.stamp = self.get_clock().now().to_msg()
        g.header.frame_id = 'odom'
        g.pose.position.x, g.pose.position.y = gx, gy
        g.pose.orientation.z, g.pose.orientation.w = math.sin(0.5*gth), math.cos(0.5*gth)
        self.cmd_log.clear()
        self.plan_ok = None
        self.goal_pub.publish(g)

        t0, settled_t, min_clr = time.monotonic(), None, float('inf')
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
            x, y, th = self.pose
            for ox, oy, r in obs_w:
                min_clr = min(min_clr, math.hypot(x - ox, y - oy) - r)
            pos_e = math.hypot(gx - x, gy - y)
            yaw_e = abs(wrap(gth - th))
            if pos_e < 0.12 and yaw_e < 0.15 and abs(self.cmd[0]) < 0.08 and abs(self.cmd[1]) < 0.10:
                settled_t = time.monotonic() - t0
                break

        pos_e = math.hypot(gx - self.pose[0], gy - self.pose[1])
        yaw_e = abs(wrap(gth - self.pose[2]))
        vs = [v for _, v, _ in self.cmd_log] or [0.0]
        ws = [w for _, _, w in self.cmd_log] or [0.0]
        dv = max((abs(b - a) for a, b in zip(vs, vs[1:])), default=0.0)
        dw = max((abs(b - a) for a, b in zip(ws, ws[1:])), default=0.0)
        clr = f"{min_clr:.2f}m" if obs_w else "n/a"
        st = f"{settled_t:.2f}s" if settled_t else f">{timeout_s:.0f}s"
        print(f"[{name:16s}] settle={st:6s} xy_err={pos_e:.3f}m yaw_err={math.degrees(yaw_e):5.1f}deg "
              f"max_v={max(vs):.2f} max_w={max(abs(w) for w in ws):.2f} max_dv={dv:.2f} max_dw={dw:.2f} clr={clr} plan_ok={self.plan_ok}")

rclpy.init()
node = Tester()
node.run_goal("1_straight_2m",    2.0,  0.0,  0.0)
node.run_goal("2_left_turn_90",   2.0,  1.5,  math.pi / 2)
node.run_goal("3_obstacle_avoid", 3.0,  0.0,  0.0, obs_body=[(1.5, 0.0, 0.35)], timeout_s=20.0)
node.run_goal("4_blocked_goal",   2.0,  0.0,  0.0, obs_body=[(2.0, 0.0, 0.50)], timeout_s=4.0)
node.set_obstacles([])
node.spin_for(0.2)
node.destroy_node()
rclpy.shutdown()
