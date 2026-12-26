// Copyright 2026 AutoTuneMPC Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRangeMin = 0.25;
constexpr double kRangeMax = 5.0;
constexpr double kSelfMaskX = 0.29;
constexpr double kSelfMaskY = 0.25;
constexpr double kDietmayerD0 = 0.10;
constexpr double kDietmayerLam = 10.0 * kPi / 180.0;
constexpr std::size_t kMinPts = 3;
constexpr std::size_t kMaxPts = 120;
constexpr double kMinChord = 0.08;
constexpr double kMaxChord = 0.90;
constexpr int kConfirmHits = 3;
constexpr double kConfirmMinChord = 0.15;
constexpr double kQAccel = 1.5;
constexpr double kRMeasVar = 0.05 * 0.05;
constexpr double kMahaGateSq = 9.21;
constexpr double kEuclidGate = 0.65;
constexpr double kDynSpeedThresh = 0.12;
constexpr double kLatchSpeedThresh = 0.22;
constexpr double kMaxPubSpeed = 1.2;
constexpr int kMaxMisses = 5;
constexpr std::size_t kMaxTracks = 16;
constexpr std::size_t kMaxPub = 8;
constexpr double kMinUncertFloorM = 0.02;
constexpr double kMaxUncertCapM = 0.08;

struct Pose2D {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct ClusterDet {
  double cx{0.0};
  double cy{0.0};
  double radius{0.25};
  double chord{0.0};
  std::size_t n_pts{0};
};

struct Track {
  int id{0};
  std::array<double, 4> x{0.0, 0.0, 0.0, 0.0};   // [cx, cy, vx, vy]
  std::array<double, 16> P{};                     // 4x4 row-major
  double radius{0.25};
  double birth_x{0.0};
  double birth_y{0.0};
  int hits{1};
  int misses{0};
  bool confirmed{false};
  bool ever_moved{false};
  int update_count{0};
  int stopped_ticks{0};
};

struct PubObs {
  double dist{0.0};
  float x{0.0f};
  float y{0.0f};
  float r{0.25f};
  float vx{0.0f};
  float vy{0.0f};
};

inline Pose2D tf_to_pose2d(const geometry_msgs::msg::TransformStamped& tf) noexcept {
  const auto& t = tf.transform.translation;
  const auto& q = tf.transform.rotation;
  const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  return {t.x, t.y, yaw};
}

// Exact O(n^3) Kuhn-Munkres / Jonker-Volgenant Hungarian solver.
std::vector<std::pair<std::size_t, std::size_t>> hungarian_min_cost(
    const std::vector<double>& cost, std::size_t n_rows, std::size_t n_cols) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  if (n_rows == 0 || n_cols == 0) {
    return pairs;
  }
  const std::size_t n = std::max(n_rows, n_cols);
  double max_c = 0.0;
  for (double c : cost) {
    if (c > max_c) max_c = c;
  }
  const double big = max_c + 1.0e6;
  std::vector<double> a((n + 1) * (n + 1), big);
  for (std::size_t i = 0; i < n_rows; ++i) {
    for (std::size_t j = 0; j < n_cols; ++j) {
      a[(i + 1) * (n + 1) + (j + 1)] = cost[i * n_cols + j];
    }
  }
  std::vector<double> u(n + 1, 0.0), v(n + 1, 0.0);
  std::vector<std::size_t> p(n + 1, 0), way(n + 1, 0);
  for (std::size_t i = 1; i <= n; ++i) {
    p[0] = i;
    std::size_t j0 = 0;
    std::vector<double> minv(n + 1, std::numeric_limits<double>::infinity());
    std::vector<bool> used(n + 1, false);
    do {
      used[j0] = true;
      const std::size_t i0 = p[j0];
      double delta = std::numeric_limits<double>::infinity();
      std::size_t j1 = 0;
      const double* row = &a[i0 * (n + 1)];
      for (std::size_t j = 1; j <= n; ++j) {
        if (!used[j]) {
          const double cur = row[j] - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      }
      for (std::size_t j = 0; j <= n; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      const std::size_t j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0 != 0);
  }
  for (std::size_t j = 1; j <= n_cols; ++j) {
    if (p[j] >= 1 && p[j] <= n_rows) {
      pairs.emplace_back(p[j] - 1, j - 1);
    }
  }
  return pairs;
}

bool kasa_circle_fit(
    const std::vector<double>& xo,
    const std::vector<double>& yo,
    const std::vector<std::size_t>& c_idx,
    double& out_cx,
    double& out_cy,
    double& out_rad,
    double& out_arc) noexcept {
  const std::size_t n = c_idx.size();
  if (n < 5) return false;
  double mx = 0.0, my = 0.0;
  for (std::size_t k : c_idx) {
    mx += xo[k];
    my += yo[k];
  }
  mx /= static_cast<double>(n);
  my /= static_cast<double>(n);
  double sxx = 0.0, syy = 0.0, sxy = 0.0, rx = 0.0, ry = 0.0, rr = 0.0;
  for (std::size_t k : c_idx) {
    const double x = xo[k] - mx;
    const double y = yo[k] - my;
    const double r2 = x * x + y * y;
    sxx += x * x;
    syy += y * y;
    sxy += x * y;
    rx += x * r2;
    ry += y * r2;
    rr += r2;
  }
  const double det2 = sxx * syy - sxy * sxy;
  if (det2 <= 1.0e-10) return false;
  const double sol0 = (syy * rx - sxy * ry) / det2;
  const double sol1 = (-sxy * rx + sxx * ry) / det2;
  const double sol2 = rr / static_cast<double>(n);
  const double lcx = 0.5 * sol0;
  const double lcy = 0.5 * sol1;
  const double rad2 = sol2 + lcx * lcx + lcy * lcy;
  if (!std::isfinite(rad2) || rad2 <= 1.0e-6) return false;
  const double rad = std::sqrt(rad2);
  if (rad < 0.11 || rad > 0.48) return false;
  double sq_err = 0.0;
  for (std::size_t k : c_idx) {
    const double d = std::hypot((xo[k] - mx) - lcx, (yo[k] - my) - lcy) - rad;
    sq_err += d * d;
  }
  if (std::sqrt(sq_err / static_cast<double>(n)) > 0.045) return false;
  out_cx = lcx + mx;
  out_cy = lcy + my;
  out_rad = rad;
  double prev_a = std::atan2(yo[c_idx[0]] - out_cy, xo[c_idx[0]] - out_cx);
  double cur_u = prev_a, min_u = prev_a, max_u = prev_a;
  for (std::size_t i = 1; i < n; ++i) {
    const double a = std::atan2(yo[c_idx[i]] - out_cy, xo[c_idx[i]] - out_cx);
    double da = a - prev_a;
    while (da > kPi) da -= 2.0 * kPi;
    while (da < -kPi) da += 2.0 * kPi;
    cur_u += da;
    prev_a = a;
    if (cur_u < min_u) min_u = cur_u;
    if (cur_u > max_u) max_u = cur_u;
  }
  out_arc = max_u - min_u;
  return true;
}

class LidarObstacleTrackerNode : public rclcpp::Node {
 public:
  LidarObstacleTrackerNode() : rclcpp::Node("lidar_obstacle_tracker") {
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "sensors/lidar2d_0/scan");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/mpc/dynamic_obstacles");

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Pre-build reusable PointCloud2 header & field layout (24 bytes/point: x,y,z,radius,vx,vy).
    cloud_msg_.height = 1;
    cloud_msg_.is_bigendian = false;
    cloud_msg_.is_dense = true;
    cloud_msg_.point_step = 24;
    const std::array<const char*, 6> names{"x", "y", "z", "radius", "vx", "vy"};
    cloud_msg_.fields.resize(6);
    for (std::size_t i = 0; i < 6; ++i) {
      cloud_msg_.fields[i].name = names[i];
      cloud_msg_.fields[i].offset = static_cast<std::uint32_t>(i * 4);
      cloud_msg_.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
      cloud_msg_.fields[i].count = 1;
    }

    auto scan_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);
    sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, scan_qos,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) { this->on_scan(std::move(msg)); });
    drain_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10), [this]() { this->drain_pending(); });

    RCLCPP_INFO(
        this->get_logger(),
        "lidar_obstacle_tracker_cpp listening on %s -> %s (odom=%s, base=%s)",
        scan_topic_.c_str(), output_topic_.c_str(), odom_frame_.c_str(), base_frame_.c_str());
  }

 private:
  std::optional<Pose2D> lookup_2d_exact(
      const std::string& target, const std::string& source, const builtin_interfaces::msg::Time& stamp) {
    try {
      const auto tp = tf2::TimePoint(
          std::chrono::seconds(stamp.sec) + std::chrono::nanoseconds(stamp.nanosec));
      const auto tf = tf_buffer_->lookupTransform(target, source, tp, tf2::durationFromSec(0.0));
      return tf_to_pose2d(tf);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  std::optional<Pose2D> lookup_2d_latest(const std::string& target, const std::string& source) {
    try {
      const auto tf = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
      return tf_to_pose2d(tf);
    } catch (const tf2::TransformException&) {
      return std::nullopt;
    }
  }

  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    if (!process_scan(*msg, /*allow_fallback=*/false)) {
      pending_scan_ = std::move(msg);
      pending_rx_tp_ = std::chrono::steady_clock::now();
    }
  }

  void drain_pending() {
    if (!pending_scan_) return;
    const double age = std::chrono::duration<double>(
                           std::chrono::steady_clock::now() - pending_rx_tp_)
                           .count();
    if (process_scan(*pending_scan_, /*allow_fallback=*/age >= 0.06)) {
      pending_scan_.reset();
    }
  }

  void extract_clusters(
      const sensor_msgs::msg::LaserScan& scan,
      const Pose2D& tf_l2b,
      const Pose2D& tf_l2o,
      std::vector<ClusterDet>& dets) {
    dets.clear();
    const std::size_t n_rays = scan.ranges.size();
    const double a_inc = static_cast<double>(scan.angle_increment);
    const double abs_inc = std::abs(a_inc);
    if (n_rays == 0 || abs_inc < 1.0e-9) return;

    const double cb = std::cos(tf_l2b.yaw), sb = std::sin(tf_l2b.yaw);
    const double co = std::cos(tf_l2o.yaw), so = std::sin(tf_l2o.yaw);
    idx_buf_.clear();
    rv_buf_.clear();
    xo_buf_.clear();
    yo_buf_.clear();
    idx_buf_.reserve(n_rays);
    rv_buf_.reserve(n_rays);
    xo_buf_.reserve(n_rays);
    yo_buf_.reserve(n_rays);

    for (std::size_t i = 0; i < n_rays; ++i) {
      const double r = static_cast<double>(scan.ranges[i]);
      if (!std::isfinite(r) || r < kRangeMin || r > kRangeMax) continue;
      const double ang = static_cast<double>(scan.angle_min) + static_cast<double>(i) * a_inc;
      const double xl = r * std::cos(ang);
      const double yl = r * std::sin(ang);
      const double xb = cb * xl - sb * yl + tf_l2b.x;
      const double yb = sb * xl + cb * yl + tf_l2b.y;
      if (std::abs(xb) < kSelfMaskX && std::abs(yb) < kSelfMaskY) continue;
      idx_buf_.push_back(i);
      rv_buf_.push_back(r);
      xo_buf_.push_back(co * xl - so * yl + tf_l2o.x);
      yo_buf_.push_back(so * xl + co * yl + tf_l2o.y);
    }
    const std::size_t m = idx_buf_.size();
    if (m < kMinPts) return;

    // Dietmayer adaptive breakpoint clustering.
    clusters_buf_.clear();
    std::vector<std::size_t> cur;
    cur.reserve(32);
    cur.push_back(0);
    for (std::size_t k = 1; k < m; ++k) {
      const double dtheta = static_cast<double>(idx_buf_[k] - idx_buf_[k - 1]) * abs_inc;
      const double d_euclid = std::hypot(xo_buf_[k] - xo_buf_[k - 1], yo_buf_[k] - yo_buf_[k - 1]);
      bool split = true;
      if (dtheta > 0.0 && dtheta < 0.85 * kDietmayerLam) {
        const double denom = std::sin(std::max(kDietmayerLam - dtheta, 1.0e-4));
        const double thresh = kDietmayerD0 + std::min(rv_buf_[k - 1], rv_buf_[k]) * std::sin(dtheta) / denom;
        split = (d_euclid > thresh);
      }
      if (split) {
        clusters_buf_.push_back(std::move(cur));
        cur.clear();
        cur.reserve(32);
      }
      cur.push_back(k);
    }
    clusters_buf_.push_back(std::move(cur));

    // Wrap-around merge for ~360 deg scans.
    const double scan_span = static_cast<double>(n_rays) * abs_inc;
    if (clusters_buf_.size() >= 2 && scan_span >= (2.0 * kPi - 5.0 * abs_inc)) {
      const std::size_t wrap_didx = (n_rays - idx_buf_.back()) + idx_buf_.front();
      const double wrap_dth = static_cast<double>(wrap_didx) * abs_inc;
      if (wrap_dth > 0.0 && wrap_dth < 0.85 * kDietmayerLam) {
        const double w_thresh =
            kDietmayerD0 + std::min(rv_buf_.back(), rv_buf_.front()) * std::sin(wrap_dth) / std::sin(kDietmayerLam - wrap_dth);
        const double w_dist = std::hypot(xo_buf_.front() - xo_buf_.back(), yo_buf_.front() - yo_buf_.back());
        if (w_dist <= w_thresh) {
          auto& last_c = clusters_buf_.back();
          last_c.insert(last_c.end(), clusters_buf_.front().begin(), clusters_buf_.front().end());
          clusters_buf_.front() = std::move(last_c);
          clusters_buf_.pop_back();
        }
      }
    }

    for (const auto& c_idx : clusters_buf_) {
      const std::size_t nc = c_idx.size();
      if (nc < kMinPts || nc > kMaxPts) continue;
      const double xs = xo_buf_[c_idx.front()], ys = yo_buf_[c_idx.front()];
      const double xe = xo_buf_[c_idx.back()], ye = yo_buf_[c_idx.back()];
      const double chx = xe - xs, chy = ye - ys;
      const double w = std::hypot(chx, chy);
      if (w < kMinChord || w > kMaxChord) continue;

      double mean_x = 0.0, mean_y = 0.0, max_r = 0.0;
      for (std::size_t k : c_idx) {
        mean_x += xo_buf_[k];
        mean_y += yo_buf_[k];
        if (rv_buf_[k] > max_r) max_r = rv_buf_[k];
      }
      mean_x /= static_cast<double>(nc);
      mean_y /= static_cast<double>(nc);
      // Reject grazing static-wall stubs split by the max-range cutoff circle.
      if (max_r > (kRangeMax - 0.15) && nc < 8U) continue;

      const double rx = mean_x - tf_l2o.x;
      const double ry = mean_y - tf_l2o.y;
      const double rnorm = std::hypot(rx, ry);
      if (rnorm < 1.0e-6) continue;
      const double urx = rx / rnorm, ury = ry / rnorm;

      const double inv_w = 1.0 / std::max(w, 1.0e-9);
      const double uchx = chx * inv_w, uchy = chy * inv_w;
      double max_perp = 0.0;
      for (std::size_t k : c_idx) {
        const double perp = std::abs((xo_buf_[k] - xs) * (-uchy) + (yo_buf_[k] - ys) * uchx);
        if (perp > max_perp) max_perp = perp;
      }
      if (nc >= 5) {
        if (w > 0.16 && max_perp < 0.018) continue;
        const double mid_x = 0.5 * (xs + xe), mid_y = 0.5 * (ys + ye);
        if ((mean_x - mid_x) * urx + (mean_y - mid_y) * ury > 0.025) continue;
      }

      double cx = 0.0, cy = 0.0, r_hat = 0.25;
      bool used_kasa = false;
      if (nc >= 5) {
        double kcx = 0.0, kcy = 0.0, krad = 0.0, karc = 0.0;
        if (kasa_circle_fit(xo_buf_, yo_buf_, c_idx, kcx, kcy, krad, karc)) {
          if (karc > (30.0 * kPi / 180.0) &&
              ((kcx - mean_x) * urx + (kcy - mean_y) * ury) > -0.02) {
            cx = kcx;
            cy = kcy;
            r_hat = std::clamp(krad, 0.15, 0.40);
            used_kasa = true;
          }
        }
      }
      if (!used_kasa) {
        if (max_perp > 0.025 && w > 0.10) {
          const double dphi = std::min(kPi, 4.0 * std::atan(2.0 * max_perp / w));
          r_hat = std::clamp(0.58 * w / std::sin(std::max(0.5 * dphi, 0.20)), 0.15, 0.40);
          const double off = r_hat * std::cos(0.5 * (kPi - dphi)) * (kPi / 4.0);
          cx = mean_x + off * urx;
          cy = mean_y + off * ury;
        } else {
          const double dth = std::min(0.5 * kPi, static_cast<double>(nc - 1) * abs_inc);
          r_hat = std::clamp(0.5 * w / std::max(std::cos(0.5 * dth), 0.5), 0.15, 0.40);
          const double off = (kPi / 4.0) * r_hat;
          cx = mean_x + off * urx;
          cy = mean_y + off * ury;
        }
      }
      dets.push_back({cx, cy, r_hat, w, nc});
    }
  }

  void kf_update(Track& tr, const ClusterDet& det, double ego_omega_abs, double det_range) noexcept {
    tr.hits += 1;
    tr.misses = 0;
    tr.update_count += 1;

    const double chord_scale = std::max(1.0, 0.28 / std::max(det.chord, 0.08));
    const double yaw_noise_std = 0.06 * ego_omega_abs * std::min(det_range, 4.0);
    const double r_eff = kRMeasVar * chord_scale * chord_scale + yaw_noise_std * yaw_noise_std;
    const double s00 = tr.P[0] + r_eff;
    const double s01 = tr.P[1];
    const double s10 = tr.P[4];
    const double s11 = tr.P[5] + r_eff;
    const double det_s = s00 * s11 - s01 * s10;
    if (det_s <= 1.0e-12) return;
    const double inv00 = s11 / det_s;
    const double inv01 = -s01 / det_s;
    const double inv10 = -s10 / det_s;
    const double inv11 = s00 / det_s;

    // K = P[:, 0:2] * S^{-1} (4x2)
    double K[4][2];
    for (int r = 0; r < 4; ++r) {
      const double p0 = tr.P[r * 4 + 0];
      const double p1 = tr.P[r * 4 + 1];
      K[r][0] = p0 * inv00 + p1 * inv10;
      K[r][1] = p0 * inv01 + p1 * inv11;
    }
    if (tr.update_count <= 2) {
      K[2][0] *= 0.35;
      K[2][1] *= 0.35;
      K[3][0] *= 0.35;
      K[3][1] *= 0.35;
    }

    const double ex = det.cx - tr.x[0];
    const double ey = det.cy - tr.x[1];
    for (int r = 0; r < 4; ++r) {
      tr.x[r] += K[r][0] * ex + K[r][1] * ey;
    }
    const double spd = std::hypot(tr.x[2], tr.x[3]);
    if (spd > kMaxPubSpeed) {
      const double sc = kMaxPubSpeed / spd;
      tr.x[2] *= sc;
      tr.x[3] *= sc;
    }

    // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
    double IKH[4][4];
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        IKH[r][c] = (r == c ? 1.0 : 0.0) - (c == 0 ? K[r][0] : (c == 1 ? K[r][1] : 0.0));
      }
    }
    double tmp[4][4]{};
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        double acc = 0.0;
        for (int j = 0; j < 4; ++j) acc += IKH[r][j] * tr.P[j * 4 + c];
        tmp[r][c] = acc;
      }
    }
    std::array<double, 16> P_new{};
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        double acc = 0.0;
        for (int j = 0; j < 4; ++j) acc += tmp[r][j] * IKH[c][j];
        acc += (K[r][0] * K[c][0] + K[r][1] * K[c][1]) * r_eff;
        P_new[r * 4 + c] = acc;
      }
    }
    tr.P = P_new;

    if (det.chord >= 0.20) {
      tr.radius = 0.7 * tr.radius + 0.3 * det.radius;
    } else if (tr.update_count <= 2) {
      tr.radius = 0.85 * tr.radius + 0.15 * det.radius;
    }
    if (!tr.confirmed && tr.hits >= kConfirmHits && det.chord >= kConfirmMinChord) {
      tr.confirmed = true;
    }
  }

  bool process_scan(const sensor_msgs::msg::LaserScan& scan, bool allow_fallback) {
    const std::string src_frame = scan.header.frame_id.empty() ? base_frame_ : scan.header.frame_id;
    auto tf_b2o = lookup_2d_exact(odom_frame_, base_frame_, scan.header.stamp);
    if (!tf_b2o) {
      if (!allow_fallback) return false;
      tf_b2o = lookup_2d_latest(odom_frame_, base_frame_);
      if (!tf_b2o) return false;
    }

    Pose2D tf_l2b{0.0, 0.0, 0.0};
    if (src_frame != base_frame_) {
      auto it = cached_l2b_.find(src_frame);
      if (it != cached_l2b_.end()) {
        tf_l2b = it->second;
      } else if (auto opt = lookup_2d_latest(base_frame_, src_frame)) {
        tf_l2b = *opt;
        cached_l2b_[src_frame] = tf_l2b;
      }
    }
    const double cb = std::cos(tf_b2o->yaw), sb = std::sin(tf_b2o->yaw);
    const Pose2D tf_l2o{
        tf_b2o->x + cb * tf_l2b.x - sb * tf_l2b.y,
        tf_b2o->y + sb * tf_l2b.x + cb * tf_l2b.y,
        tf_b2o->yaw + tf_l2b.yaw};

    const double stamp_s =
        static_cast<double>(scan.header.stamp.sec) + 1.0e-9 * static_cast<double>(scan.header.stamp.nanosec);
    double dt = 0.05;
    if (has_last_stamp_) {
      dt = stamp_s - last_stamp_s_;
      if (dt <= 1.0e-4 || dt > 1.0) {
        if (dt < -0.1 || dt > 2.0) {
          tracks_.clear();
        }
        dt = 0.05;
      }
    }
    has_last_stamp_ = true;
    last_stamp_s_ = stamp_s;
    double ego_omega_abs = 0.0;
    if (has_last_yaw_ && dt > 1.0e-3) {
      double dyaw = tf_b2o->yaw - last_yaw_;
      while (dyaw > kPi) dyaw -= 2.0 * kPi;
      while (dyaw < -kPi) dyaw += 2.0 * kPi;
      ego_omega_abs = std::min(3.0, std::abs(dyaw) / dt);
    }
    has_last_yaw_ = true;
    last_yaw_ = tf_b2o->yaw;

    // 1. Predict all active tracks (4-state CV model).
    const double dt2 = dt * dt;
    const double dt3 = dt2 * dt;
    const double dt4 = dt2 * dt2;
    const double q00 = 0.25 * dt4 * kQAccel;
    const double q02 = 0.5 * dt3 * kQAccel;
    const double q22 = dt2 * kQAccel;
    const double F[4][4] = {
        {1.0, 0.0, dt, 0.0},
        {0.0, 1.0, 0.0, dt},
        {0.0, 0.0, 1.0, 0.0},
        {0.0, 0.0, 0.0, 1.0},
    };
    for (auto& tr : tracks_) {
      tr.x[0] += dt * tr.x[2];
      tr.x[1] += dt * tr.x[3];
      double fp[4][4]{};
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          double acc = 0.0;
          for (int j = 0; j < 4; ++j) acc += F[r][j] * tr.P[j * 4 + c];
          fp[r][c] = acc;
        }
      }
      std::array<double, 16> Pn{};
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          double acc = 0.0;
          for (int j = 0; j < 4; ++j) acc += fp[r][j] * F[c][j];
          Pn[r * 4 + c] = acc;
        }
      }
      Pn[0] += q00;  Pn[2] += q02;
      Pn[5] += q00;  Pn[7] += q02;
      Pn[8] += q02;  Pn[10] += q22;
      Pn[13] += q02; Pn[15] += q22;
      tr.P = Pn;
    }

    // 2. Extract compact clusters.
    extract_clusters(scan, tf_l2b, tf_l2o, dets_buf_);

    // 3. Mahalanobis + Euclidean gated Hungarian assignment.
    const std::size_t nt = tracks_.size();
    const std::size_t nd = dets_buf_.size();
    std::vector<bool> matched_t(nt, false), matched_d(nd, false);
    if (nt > 0 && nd > 0) {
      constexpr double kBig = 1.0e6;
      std::vector<double> cost(nt * nd, kBig);
      for (std::size_t ti = 0; ti < nt; ++ti) {
        const auto& tr = tracks_[ti];
        const double s00 = tr.P[0] + kRMeasVar;
        const double s01 = tr.P[1];
        const double s11 = tr.P[5] + kRMeasVar;
        const double det_s = s00 * s11 - s01 * s01;
        if (det_s <= 1.0e-12) continue;
        const double inv00 = s11 / det_s;
        const double inv01 = -s01 / det_s;
        const double inv11 = s00 / det_s;
        for (std::size_t di = 0; di < nd; ++di) {
          const double dx = dets_buf_[di].cx - tr.x[0];
          const double dy = dets_buf_[di].cy - tr.x[1];
          if (std::hypot(dx, dy) > kEuclidGate) continue;
          const double d_m2 = dx * (inv00 * dx + inv01 * dy) + dy * (inv01 * dx + inv11 * dy);
          if (d_m2 <= kMahaGateSq) {
            cost[ti * nd + di] = d_m2;
          }
        }
      }
      for (const auto& [ti, di] : hungarian_min_cost(cost, nt, nd)) {
        if (cost[ti * nd + di] < 0.5 * kBig) {
          matched_t[ti] = true;
          matched_d[di] = true;
          const double det_r = std::hypot(dets_buf_[di].cx - tf_b2o->x, dets_buf_[di].cy - tf_b2o->y);
          kf_update(tracks_[ti], dets_buf_[di], ego_omega_abs, det_r);
        }
      }
    }

    // 4. Coast & prune unmatched tracks.
    std::vector<Track> surviving;
    surviving.reserve(tracks_.size());
    for (std::size_t ti = 0; ti < nt; ++ti) {
      if (!matched_t[ti]) tracks_[ti].misses += 1;
      if (tracks_[ti].misses <= kMaxMisses) {
        surviving.push_back(tracks_[ti]);
      }
    }
    tracks_ = std::move(surviving);

    // 5. Birth tentative tracks for unmatched detections.
    for (std::size_t di = 0; di < nd; ++di) {
      if (matched_d[di]) continue;
      if (tracks_.size() >= kMaxTracks) {
        std::optional<std::size_t> worst_idx;
        double worst_d = -1.0;
        for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
          if (tracks_[ti].confirmed) continue;
          const double d = std::hypot(tracks_[ti].x[0] - tf_b2o->x, tracks_[ti].x[1] - tf_b2o->y);
          if (d > worst_d) {
            worst_d = d;
            worst_idx = ti;
          }
        }
        if (!worst_idx) continue;
        tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(*worst_idx));
      }
      Track tr{};
      tr.id = next_id_++;
      tr.x = {dets_buf_[di].cx, dets_buf_[di].cy, 0.0, 0.0};
      tr.P.fill(0.0);
      tr.P[0] = 0.05 * 0.05;
      tr.P[5] = 0.05 * 0.05;
      tr.P[10] = 0.8 * 0.8;
      tr.P[15] = 0.8 * 0.8;
      tr.radius = dets_buf_[di].radius;
      tr.birth_x = dets_buf_[di].cx;
      tr.birth_y = dets_buf_[di].cy;
      tracks_.push_back(tr);
    }

    // 6. Select up to kMaxPub nearest confirmed dynamic tracks & publish PointCloud2.
    pub_buf_.clear();
    for (auto& tr : tracks_) {
      if (!tr.confirmed) continue;
      const double spd = std::hypot(tr.x[2], tr.x[3]);
      const double disp = std::hypot(tr.x[0] - tr.birth_x, tr.x[1] - tr.birth_y);
      if (spd < 0.08) {
        tr.stopped_ticks += 1;
      } else {
        tr.stopped_ticks = 0;
      }
      if (spd >= kLatchSpeedThresh && disp >= 0.15) tr.ever_moved = true;
      if (tr.ever_moved && tr.stopped_ticks > 80) tr.ever_moved = false;
      if ((spd < kDynSpeedThresh || disp < 0.15) && !tr.ever_moved) continue;
      double vx = tr.x[2], vy = tr.x[3];
      if (spd > kMaxPubSpeed) {
        const double sc = kMaxPubSpeed / spd;
        vx *= sc;
        vy *= sc;
      }
      const double tr_half = 0.5 * (tr.P[0] + tr.P[5]);
      const double disc = std::hypot(0.5 * (tr.P[0] - tr.P[5]), tr.P[1]);
      const double lam_max = std::max(0.0, tr_half + disc);
      const double uncert_pad = std::clamp(std::sqrt(lam_max), kMinUncertFloorM, kMaxUncertCapM);
      const double r_pub = tr.radius + uncert_pad;
      const double dist = std::hypot(tr.x[0] - tf_b2o->x, tr.x[1] - tf_b2o->y);
      pub_buf_.push_back({dist, static_cast<float>(tr.x[0]), static_cast<float>(tr.x[1]),
                          static_cast<float>(r_pub), static_cast<float>(vx), static_cast<float>(vy)});
    }
    std::sort(pub_buf_.begin(), pub_buf_.end(),
              [](const PubObs& a, const PubObs& b) { return a.dist < b.dist; });
    const std::size_t n_pub = std::min(pub_buf_.size(), kMaxPub);

    cloud_msg_.header.frame_id = odom_frame_;
    cloud_msg_.header.stamp = scan.header.stamp;
    cloud_msg_.width = static_cast<std::uint32_t>(n_pub);
    cloud_msg_.row_step = static_cast<std::uint32_t>(24 * n_pub);
    cloud_msg_.data.resize(24 * n_pub);
    for (std::size_t i = 0; i < n_pub; ++i) {
      const float vals[6] = {pub_buf_[i].x, pub_buf_[i].y, 0.0f, pub_buf_[i].r, pub_buf_[i].vx, pub_buf_[i].vy};
      std::memcpy(cloud_msg_.data.data() + i * 24, vals, 24);
    }
    pub_->publish(cloud_msg_);
    return true;
  }

  std::string scan_topic_, odom_frame_, base_frame_, output_topic_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr drain_timer_;

  std::unordered_map<std::string, Pose2D> cached_l2b_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr pending_scan_;
  std::chrono::steady_clock::time_point pending_rx_tp_{};

  bool has_last_stamp_{false};
  double last_stamp_s_{0.0};
  bool has_last_yaw_{false};
  double last_yaw_{0.0};
  int next_id_{1};
  std::vector<Track> tracks_;
  std::vector<std::size_t> idx_buf_;
  std::vector<double> rv_buf_, xo_buf_, yo_buf_;
  std::vector<std::vector<std::size_t>> clusters_buf_;
  std::vector<ClusterDet> dets_buf_;
  std::vector<PubObs> pub_buf_;
  sensor_msgs::msg::PointCloud2 cloud_msg_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LidarObstacleTrackerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
