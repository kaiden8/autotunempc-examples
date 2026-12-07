import math
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster


class FakeSim(Node):
    def __init__(self):
        super().__init__("fake_sim")
        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.scale_v = 1.0
        self.scale_w = 1.0
        self.drag_v = 0.0
        self.last_cmd = self.get_clock().now()
        self.create_subscription(Twist, "/cmd_vel", self.cb, 10)
        self.create_subscription(Float64MultiArray, "/sim_disturbance", self._on_disturbance, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_br = TransformBroadcaster(self)
        self.stf_br = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id, st.child_frame_id = "map", "odom"
        st.transform.rotation.w = 1.0
        self.stf_br.sendTransform(st)
        self.create_timer(0.02, self.step)

    def _on_disturbance(self, msg: Float64MultiArray):
        if len(msg.data) >= 1:
            self.scale_v = float(msg.data[0])
        if len(msg.data) >= 2:
            self.scale_w = float(msg.data[1])
        if len(msg.data) >= 3:
            self.drag_v = max(0.0, float(msg.data[2]))

    def cb(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z
        self.last_cmd = self.get_clock().now()

    def step(self):
        now = self.get_clock().now()
        if (now - self.last_cmd).nanoseconds > 5e8:
            self.v = self.w = 0.0
        dt = 0.02
        scaled_v = self.v * self.scale_v
        if abs(scaled_v) <= self.drag_v:
            eff_v = 0.0
        else:
            eff_v = scaled_v - math.copysign(self.drag_v, scaled_v)
        eff_w = self.w * self.scale_w
        self.x += eff_v * math.cos(self.yaw) * dt
        self.y += eff_v * math.sin(self.yaw) * dt
        self.yaw += eff_w * dt
        qz, qw = math.sin(self.yaw / 2.0), math.cos(self.yaw / 2.0)
        stamp = now.to_msg()

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = eff_v, eff_w
        self.odom_pub.publish(odom)

        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id = stamp, "odom"
        tf.child_frame_id = "base_link"
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tf_br.sendTransform(tf)


def main():
    rclpy.init()
    node = FakeSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
