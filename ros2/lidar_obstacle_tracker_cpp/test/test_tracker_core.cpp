// Apache-2.0
#include "lidar_obstacle_tracker/tracker_core.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <vector>

using lidar_tracker::LidarObstacleTrackerCore;
using lidar_tracker::ScanInput;
using lidar_tracker::TrackerParams;
using lidar_tracker::Transform3;
using lidar_tracker::Twist2;
using lidar_tracker::apply;
using lidar_tracker::transform_from_quat_xyz;

static int g_fails = 0;

#define CHECK(cond, msg)                                                                 \
  do {                                                                                   \
    if (!(cond)) {                                                                       \
      std::fprintf(stderr, "FAIL %s:%d %s\n", __FILE__, __LINE__, msg);                   \
      ++g_fails;                                                                         \
    }                                                                                    \
  } while (0)

static Transform3 yaw_pose(double x, double y, double yaw) {
  const double h = 0.5 * yaw;
  return transform_from_quat_xyz(0.0, 0.0, std::sin(h), std::cos(h), x, y, 0.0);
}

static Transform3 laser_extrinsic_rolled() {
  // Matches Blaze /tf_static base_link -> laser_link: 180 deg roll.
  return transform_from_quat_xyz(1.0, 0.0, 0.0, 0.0, 0.291, 0.0043, 0.4355);
}

struct Disk {
  double x;
  double y;
  double r;
};

static void inv_apply(const Transform3& T, double x, double y, double z, double out[3]) {
  const double dx = x - T.t[0], dy = y - T.t[1], dz = z - T.t[2];
  out[0] = T.R[0] * dx + T.R[3] * dy + T.R[6] * dz;
  out[1] = T.R[1] * dx + T.R[4] * dy + T.R[7] * dz;
  out[2] = T.R[2] * dx + T.R[5] * dy + T.R[8] * dz;
}

static void raycast_disks(
    const std::vector<Disk>& disks,
    const Transform3& odom_from_base,
    const Transform3& base_from_laser,
    std::vector<float>& ranges,
    double angle_min,
    double angle_inc) {
  std::fill(ranges.begin(), ranges.end(), std::numeric_limits<float>::infinity());
  const Transform3 odom_from_laser = lidar_tracker::multiply(odom_from_base, base_from_laser);
  const double lx = odom_from_laser.t[0];
  const double ly = odom_from_laser.t[1];
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double ang = angle_min + static_cast<double>(i) * angle_inc;
    // Ray direction in laser frame, then to odom.
    double d_l[3] = {std::cos(ang), std::sin(ang), 0.0};
    double d_o[3];
    d_o[0] = odom_from_laser.R[0] * d_l[0] + odom_from_laser.R[1] * d_l[1];
    d_o[1] = odom_from_laser.R[3] * d_l[0] + odom_from_laser.R[4] * d_l[1];
    const double dn = std::hypot(d_o[0], d_o[1]);
    if (dn < 1e-12) continue;
    d_o[0] /= dn;
    d_o[1] /= dn;
    double best = std::numeric_limits<double>::infinity();
    for (const auto& dsk : disks) {
      const double fx = lx - dsk.x;
      const double fy = ly - dsk.y;
      const double b = 2.0 * (fx * d_o[0] + fy * d_o[1]);
      const double c = fx * fx + fy * fy - dsk.r * dsk.r;
      const double disc = b * b - 4.0 * c;
      if (disc < 0.0) continue;
      const double sd = std::sqrt(disc);
      const double t0 = 0.5 * (-b - sd);
      const double t1 = 0.5 * (-b + sd);
      const double t = (t0 > 1e-4) ? t0 : t1;
      if (t > 1e-4 && t < best) best = t;
    }
    if (std::isfinite(best)) ranges[i] = static_cast<float>(best);
  }
  (void)inv_apply;
}

int main() {
  // 1) 180-deg roll: laser +Y maps to base -Y.
  {
    const Transform3 T = laser_extrinsic_rolled();
    double out[3];
    apply(T, 0.0, 1.0, 0.0, out);
    CHECK(std::abs(out[0] - 0.291) < 1e-9, "roll keeps x translation");
    CHECK(out[1] < 0.0, "180-deg roll must flip laser +Y to base -Y");
    CHECK(std::abs(out[1] + 1.0 - 0.0043) < 1e-5, "flipped Y plus translation");
  }

  const double angle_min = -3.141592653589793;
  const double angle_inc = 2.0 * 3.141592653589793 / 720.0;
  const int n = 720;

  // 2) Yaw-rotation invariance around static points.
  {
    TrackerParams p;
    p.enable_scan_deskew = false;
    p.self_mask_x = 0.35;
    p.self_mask_y = 0.27;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    std::vector<Disk> world{{2.10, 1.20, 0.12}};
    Twist2 tw;
    double last_x = 0, last_y = 0;
    bool have = false;
    double max_speed = 0;
    double max_drift = 0;
    for (int k = 0; k < 40; ++k) {
      const double yaw = (k < 10) ? 0.0 : (0.5 * 3.141592653589793) * std::min(1.0, (k - 10) / 20.0);
      const Transform3 pose = yaw_pose(0.0, 0.0, yaw);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.time_increment = 0.0;
      scan.scan_time = 0.04;
      scan.range_min = 0.08;
      scan.range_max = 25.0;
      scan.stamp_s = 0.04 * k;
      const auto out = core.process(scan, pose, tw);
      const lidar_tracker::PublishedTrack* best = nullptr;
      double best_d = 1e9;
      for (const auto& tr : out.all_confirmed) {
        const double d = std::hypot(tr.x - 2.10, tr.y - 1.20);
        if (d < best_d) {
          best_d = d;
          best = &tr;
        }
      }
      if (best && k >= 8) {
        max_speed = std::max(max_speed, best->speed);
        if (have) {
          max_drift = std::max(max_drift, std::hypot(best->x - last_x, best->y - last_y));
        }
        last_x = best->x;
        last_y = best->y;
        have = true;
        CHECK(best_d < 0.25, "static cluster stays near true world point");
      }
    }
    CHECK(have, "static track confirmed during yaw");
    CHECK(max_speed < 0.05, "static yaw sweep speed near 0");
    CHECK(max_drift < 0.01, "static world drift < 1 cm after confirm");
  }

  // 3) self_mask_x/y enforcement: a return inside the mask must not create a track.
  {
    TrackerParams p;
    p.self_mask_x = 0.35;
    p.self_mask_y = 0.27;
    p.enable_scan_deskew = false;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    // Point in base at (0.10, 0.05) is inside the mask.
    std::vector<Disk> world{{0.10, 0.05, 0.04}};
    Twist2 tw;
    int confirmed = 0;
    for (int k = 0; k < 8; ++k) {
      const Transform3 pose = yaw_pose(0, 0, 0);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.range_min = 0.0;
      scan.range_max = 25.0;
      scan.stamp_s = 0.04 * k;
      const auto out = core.process(scan, pose, tw);
      confirmed += static_cast<int>(out.all_confirmed.size());
    }
    CHECK(confirmed == 0, "self-mask rejects chassis returns");
  }

  // 4) IMM static vs moving.
  {
    TrackerParams p;
    p.enable_scan_deskew = false;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    Twist2 tw;
    bool saw_moving = false;
    bool static_quiet = true;
    for (int k = 0; k < 30; ++k) {
      const double mx = 1.6 + 0.04 * std::max(0, k - 8);
      std::vector<Disk> world{{3.05, -1.52, 0.12}, {mx, 0.79, 0.12}};
      const Transform3 pose = yaw_pose(0, 0, 0);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.range_min = 0.08;
      scan.range_max = 25.0;
      scan.stamp_s = 0.05 * k;
      const auto out = core.process(scan, pose, tw);
      for (const auto& tr : out.all_confirmed) {
        if (std::hypot(tr.x - 3.1, tr.y + 1.5) < 0.35 && k > 12) {
          if (tr.speed > 0.12 || tr.p_moving > 0.55) static_quiet = false;
        }
      }
      for (const auto& tr : out.published) {
        if (tr.x > 1.5 && tr.y > 0.4) saw_moving = true;
      }
    }
    CHECK(static_quiet, "static clutter stays below move threshold");
    CHECK(saw_moving, "translating cluster is published as moving");
  }

  // 5) Leg-pair merging: two nearby movers become one published track.
  {
    TrackerParams p;
    p.enable_scan_deskew = false;
    p.leg_merge_dist_m = 0.48;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    Twist2 tw;
    int max_pub = 0;
    int merged = 0;
    for (int k = 0; k < 24; ++k) {
      const double x = 1.8 + 0.03 * k;
      std::vector<Disk> world{{x, 0.42, 0.055}, {x, 0.84, 0.055}};
      const Transform3 pose = yaw_pose(0, 0, 0);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.range_min = 0.08;
      scan.range_max = 25.0;
      scan.stamp_s = 0.05 * k;
      const auto out = core.process(scan, pose, tw);
      if (k > 10) {
        max_pub = std::max(max_pub, static_cast<int>(out.published.size()));
        merged += out.n_merged_pairs;
      }
    }
    CHECK(merged > 0, "leg pair merge fired");
    CHECK(max_pub <= 1, "merged legs publish as one obstacle");
  }

  // 6) scan_static masks a moving body and restores rays after it stops.
  {
    TrackerParams p;
    p.enable_scan_deskew = false;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    Twist2 tw;
    int masked_while_moving = 0;
    int finite_after_stop = 0;
    for (int k = 0; k < 40; ++k) {
      const double x = (k < 20) ? (1.7 + 0.04 * k) : (1.7 + 0.04 * 19);
      std::vector<Disk> world{{x, 0.70, 0.14}};
      const Transform3 pose = yaw_pose(0, 0, 0);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.range_min = 0.08;
      scan.range_max = 25.0;
      scan.stamp_s = 0.05 * k;
      const auto out = core.process(scan, pose, tw);
      int raw_hits = 0, static_hits = 0;
      for (int i = 0; i < n; ++i) {
        if (std::isfinite(ranges[static_cast<std::size_t>(i)])) ++raw_hits;
        if (std::isfinite(out.static_ranges[static_cast<std::size_t>(i)])) ++static_hits;
      }
      if (k >= 12 && k < 20 && raw_hits > 0 && static_hits < raw_hits) ++masked_while_moving;
      if (k >= 34 && raw_hits > 0 && static_hits == raw_hits) ++finite_after_stop;
    }
    CHECK(masked_while_moving > 0, "moving human rays masked in scan_static");
    CHECK(finite_after_stop > 0, "stopped human rays restored in scan_static");
  }

  // 7) Nobody disappears: rays are masked only for a mover that is published in the same frame. Covers the first
  // frames of a new track and more movers than max_publish.
  for (const std::size_t max_publish : {std::size_t{8}, std::size_t{1}}) {
    TrackerParams p;
    p.enable_scan_deskew = false;
    p.max_publish = max_publish;
    LidarObstacleTrackerCore core(p);
    core.set_base_from_laser(laser_extrinsic_rolled());
    Twist2 tw;
    int invisible = 0;
    int masked_frames = 0;
    for (int k = 0; k < 40; ++k) {
      const std::vector<Disk> world{{1.4 + 0.05 * k, 1.10, 0.14}, {3.6 - 0.045 * k, -1.30, 0.14}};
      const Transform3 pose = yaw_pose(0, 0, 0);
      std::vector<float> ranges(static_cast<std::size_t>(n));
      raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
      ScanInput scan;
      scan.ranges = ranges.data();
      scan.n = ranges.size();
      scan.angle_min = angle_min;
      scan.angle_increment = angle_inc;
      scan.range_min = 0.08;
      scan.range_max = 25.0;
      scan.stamp_s = 0.04 * k;
      const auto out = core.process(scan, pose, tw);
      const Transform3 odom_from_laser = lidar_tracker::multiply(pose, laser_extrinsic_rolled());
      bool any_masked = false;
      for (int i = 0; i < n; ++i) {
        const float r = ranges[static_cast<std::size_t>(i)];
        if (!std::isfinite(r) || std::isfinite(out.static_ranges[static_cast<std::size_t>(i)])) continue;
        any_masked = true;
        const double ang = angle_min + i * angle_inc;
        double hit[3];
        apply(odom_from_laser, r * std::cos(ang), r * std::sin(ang), 0.0, hit);
        bool reported = false;
        for (const auto& tr : out.published) {
          reported = reported || std::hypot(tr.x - hit[0], tr.y - hit[1]) < 0.80;
        }
        if (!reported) ++invisible;
      }
      masked_frames += any_masked ? 1 : 0;
    }
    CHECK(masked_frames > 10, "movers are masked in scan_static");
    CHECK(invisible == 0, "a masked mover is always published");
  }

  // 8) No-return rays (0.0 on this LiDAR), inf and NaN pass through /scan_static unchanged.
  {
    LidarObstacleTrackerCore core;
    core.set_base_from_laser(laser_extrinsic_rolled());
    std::vector<float> ranges(static_cast<std::size_t>(n), 0.0f);
    ranges[10] = std::numeric_limits<float>::infinity();
    ranges[11] = std::numeric_limits<float>::quiet_NaN();
    ranges[12] = 24.0f;
    ScanInput scan;
    scan.ranges = ranges.data();
    scan.n = ranges.size();
    scan.angle_min = angle_min;
    scan.angle_increment = angle_inc;
    scan.range_min = 0.08;
    scan.range_max = 25.0;
    const auto out = core.process(scan, yaw_pose(0, 0, 0), Twist2{});
    CHECK(out.static_ranges.size() == ranges.size(), "scan_static keeps the ray count");
    CHECK(out.static_ranges[0] == 0.0f && std::isinf(out.static_ranges[10]) && std::isnan(out.static_ranges[11]) &&
              out.static_ranges[12] == 24.0f,
          "scan_static leaves no-return and far rays alone");
    CHECK(out.published.empty() && out.all_confirmed.empty(), "no-return rays make no tracks");
  }

  // 9) Walking-speed estimate: a 1.0 m/s disk must not read 10-14% slow, and a
  // 1.8 m/s disk must not be clamped to the old 1.2 m/s pedestrian cap.
  {
    auto run_walker = [&](double speed, double& mean_pub, double& peak_pub) {
      TrackerParams p;
      p.enable_scan_deskew = false;
      LidarObstacleTrackerCore core(p);
      core.set_base_from_laser(laser_extrinsic_rolled());
      Twist2 tw;
      double sum = 0.0;
      int n_samp = 0;
      peak_pub = 0.0;
      int first = -1;
      for (int k = 0; k < 80; ++k) {
        const double x = 4.4 - speed * 0.04 * k;
        if (x < 0.8) break;
        std::vector<Disk> world{{x, 0.80, 0.14}};
        const Transform3 pose = yaw_pose(0, 0, 0);
        std::vector<float> ranges(static_cast<std::size_t>(n));
        raycast_disks(world, pose, laser_extrinsic_rolled(), ranges, angle_min, angle_inc);
        ScanInput scan;
        scan.ranges = ranges.data();
        scan.n = ranges.size();
        scan.angle_min = angle_min;
        scan.angle_increment = angle_inc;
        scan.range_min = 0.08;
        scan.range_max = 25.0;
        scan.stamp_s = 0.04 * k;
        const auto out = core.process(scan, pose, tw);
        if (out.published.empty()) continue;
        if (first < 0) first = k;
        peak_pub = std::max(peak_pub, out.published[0].speed);
        if (k > first + 8) {
          sum += out.published[0].speed;
          ++n_samp;
        }
      }
      mean_pub = (n_samp > 0) ? (sum / n_samp) : 0.0;
    };
    double mean_walk = 0.0, peak_walk = 0.0;
    run_walker(1.0, mean_walk, peak_walk);
    CHECK(mean_walk > 0.92 && mean_walk < 1.08, "1.0 m/s walker published within 8%");
    double mean_brisk = 0.0, peak_brisk = 0.0;
    run_walker(1.8, mean_brisk, peak_brisk);
    CHECK(mean_brisk > 1.50, "1.8 m/s walker is not clamped to 1.2 m/s");
    CHECK(peak_brisk <= 2.4 + 1e-9, "published speed stays inside the 2.4 m/s cap");
  }

  if (g_fails) {
    std::fprintf(stderr, "%d checks failed\n", g_fails);
    return 1;
  }
  std::printf("all tracker core tests passed\n");
  return 0;
}
