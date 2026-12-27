// Apache-2.0
// Thin ROS 2 wrapper around LidarObstacleTrackerCore.
#include "lidar_obstacle_tracker/tracker_core.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class LidarObstacleTrackerNode : public rclcpp::Node {
 public:
  LidarObstacleTrackerNode() : rclcpp::Node("lidar_obstacle_tracker") {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odometry/filtered");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    laser_frame_ = declare_parameter<std::string>("laser_frame", "laser_link");
    output_topic_ = declare_parameter<std::string>("output_topic", "/mpc/dynamic_obstacles");
    static_scan_topic_ = declare_parameter<std::string>("static_scan_topic", "/scan_static");

    lidar_tracker::TrackerParams p;
    p.self_mask_x = declare_parameter<double>("self_mask_x", 0.35);
    p.self_mask_y = declare_parameter<double>("self_mask_y", 0.27);
    p.enable_scan_deskew = declare_parameter<bool>("enable_scan_deskew", true);
    p.move_prob_thresh = declare_parameter<double>("move_prob_thresh", 0.55);
    p.leg_merge_dist_m = declare_parameter<double>("leg_merge_dist_m", 0.48);
    p.static_mask_pad_m = declare_parameter<double>("static_mask_pad_m", 0.25);
    core_.set_params(p);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cloud_msg_.height = 1;
    cloud_msg_.is_bigendian = false;
    cloud_msg_.is_dense = true;
    cloud_msg_.point_step = 24;
    const char* names[6] = {"x", "y", "z", "radius", "vx", "vy"};
    cloud_msg_.fields.resize(6);
    for (int i = 0; i < 6; ++i) {
      cloud_msg_.fields[static_cast<std::size_t>(i)].name = names[i];
      cloud_msg_.fields[static_cast<std::size_t>(i)].offset = static_cast<std::uint32_t>(i * 4);
      cloud_msg_.fields[static_cast<std::size_t>(i)].datatype = sensor_msgs::msg::PointField::FLOAT32;
      cloud_msg_.fields[static_cast<std::size_t>(i)].count = 1;
    }

    auto scan_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);
    static_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(static_scan_topic_, scan_qos);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, scan_qos,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { on_scan(std::move(msg)); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(rclcpp::KeepLast(20)).best_effort(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
          last_twist_.vx = msg->twist.twist.linear.x;
          last_twist_.vy = msg->twist.twist.linear.y;
          last_twist_.wz = msg->twist.twist.angular.z;
          last_twist_.valid = std::isfinite(last_twist_.vx) && std::isfinite(last_twist_.vy) &&
                              std::isfinite(last_twist_.wz);
        });
    drain_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { drain_pending(); });

    RCLCPP_INFO(
        get_logger(),
        "lidar_obstacle_tracker_cpp v2 listening on %s -> %s / %s (self_mask %.2f x %.2f)",
        scan_topic_.c_str(), output_topic_.c_str(), static_scan_topic_.c_str(), p.self_mask_x,
        p.self_mask_y);
  }

 private:
  bool lookup_tf(
      const std::string& target,
      const std::string& source,
      const builtin_interfaces::msg::Time& stamp,
      bool allow_fallback,
      lidar_tracker::Transform3& out) {
    try {
      const auto tp = tf2::TimePoint(
          std::chrono::seconds(stamp.sec) + std::chrono::nanoseconds(stamp.nanosec));
      const auto tf = tf_buffer_->lookupTransform(target, source, tp, tf2::durationFromSec(0.05));
      const auto& q = tf.transform.rotation;
      const auto& t = tf.transform.translation;
      out = lidar_tracker::transform_from_quat_xyz(q.x, q.y, q.z, q.w, t.x, t.y, t.z);
      return true;
    } catch (const tf2::TransformException& ex) {
      if (!allow_fallback) return false;
      try {
        const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
        const auto& q = tf.transform.rotation;
        const auto& t = tf.transform.translation;
        out = lidar_tracker::transform_from_quat_xyz(q.x, q.y, q.z, q.w, t.x, t.y, t.z);
        ++tf_fallback_count_;
        RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "TF %s <- %s exact stamp failed (%s); fallback count=%llu", target.c_str(),
            source.c_str(), ex.what(), static_cast<unsigned long long>(tf_fallback_count_));
        return true;
      } catch (const tf2::TransformException&) {
        return false;
      }
    }
  }

  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    if (!process_scan(*msg, false)) {
      pending_scan_ = std::move(msg);
      pending_rx_tp_ = std::chrono::steady_clock::now();
    }
  }

  void drain_pending() {
    if (!pending_scan_) return;
    const double age =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - pending_rx_tp_).count();
    if (process_scan(*pending_scan_, age >= 0.06)) pending_scan_.reset();
  }

  bool process_scan(const sensor_msgs::msg::LaserScan& scan, bool allow_fallback) {
    const std::string src = scan.header.frame_id.empty() ? laser_frame_ : scan.header.frame_id;
    lidar_tracker::Transform3 odom_from_base;
    lidar_tracker::Transform3 base_from_laser;
    if (!lookup_tf(odom_frame_, base_frame_, scan.header.stamp, allow_fallback, odom_from_base)) {
      return false;
    }
    if (!lookup_tf(base_frame_, src, scan.header.stamp, allow_fallback, base_from_laser)) {
      return false;
    }
    core_.set_base_from_laser(base_from_laser);

    lidar_tracker::ScanInput in;
    in.ranges = scan.ranges.data();
    in.n = scan.ranges.size();
    in.angle_min = scan.angle_min;
    in.angle_increment = scan.angle_increment;
    in.time_increment = scan.time_increment;
    in.scan_time = scan.scan_time;
    in.range_min = scan.range_min;
    in.range_max = scan.range_max;
    in.stamp_s = static_cast<double>(scan.header.stamp.sec) +
                 1.0e-9 * static_cast<double>(scan.header.stamp.nanosec);

    lidar_tracker::Twist2 twist = last_twist_;
    if (!twist.valid) {
      ++twist_fallback_count_;
    }
    const auto out = core_.process(in, odom_from_base, twist);

    cloud_msg_.header = scan.header;
    cloud_msg_.header.frame_id = odom_frame_;
    cloud_msg_.width = static_cast<std::uint32_t>(out.published.size());
    cloud_msg_.row_step = 24 * cloud_msg_.width;
    cloud_msg_.data.resize(cloud_msg_.row_step);
    for (std::size_t i = 0; i < out.published.size(); ++i) {
      const float vals[6] = {
          static_cast<float>(out.published[i].x),
          static_cast<float>(out.published[i].y),
          0.0f,
          static_cast<float>(out.published[i].radius),
          static_cast<float>(out.published[i].vx),
          static_cast<float>(out.published[i].vy)};
      std::memcpy(cloud_msg_.data.data() + i * 24, vals, 24);
    }
    pub_->publish(cloud_msg_);

    sensor_msgs::msg::LaserScan st = scan;
    if (out.static_ranges.size() == scan.ranges.size()) {
      st.ranges = out.static_ranges;
    }
    static_pub_->publish(st);
    return true;
  }

  lidar_tracker::LidarObstacleTrackerCore core_{};
  lidar_tracker::Twist2 last_twist_{};
  std::string scan_topic_, odom_topic_, odom_frame_, base_frame_, laser_frame_;
  std::string output_topic_, static_scan_topic_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr static_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr drain_timer_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr pending_scan_;
  std::chrono::steady_clock::time_point pending_rx_tp_{};
  sensor_msgs::msg::PointCloud2 cloud_msg_{};
  std::uint64_t tf_fallback_count_{0};
  std::uint64_t twist_fallback_count_{0};
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarObstacleTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
