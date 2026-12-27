#include "lidar_obstacle_tracker/tracker_c_api.h"
#include "lidar_obstacle_tracker/tracker_core.hpp"

#include <algorithm>
#include <limits>

struct TrackerHandle {
  lidar_tracker::LidarObstacleTrackerCore core;
};

TrackerHandle* tracker_create(void) { return new TrackerHandle(); }

void tracker_destroy(TrackerHandle* h) { delete h; }

void tracker_reset(TrackerHandle* h) {
  if (h) h->core.reset();
}

void tracker_set_self_mask(TrackerHandle* h, double mask_x, double mask_y) {
  if (!h) return;
  auto p = h->core.params();
  p.self_mask_x = mask_x;
  p.self_mask_y = mask_y;
  h->core.set_params(p);
}

void tracker_set_base_from_laser(
    TrackerHandle* h,
    double qx, double qy, double qz, double qw,
    double tx, double ty, double tz) {
  if (!h) return;
  h->core.set_base_from_laser(
      lidar_tracker::transform_from_quat_xyz(qx, qy, qz, qw, tx, ty, tz));
}

int tracker_process_scan_ex(
    TrackerHandle* h,
    double stamp_s,
    int n_rays,
    const float* ranges,
    double angle_min,
    double angle_increment,
    double time_increment,
    double scan_time,
    double range_min,
    double range_max,
    double ox, double oy, double oz,
    double oqx, double oqy, double oqz, double oqw,
    double vx, double vy, double wz,
    int twist_valid,
    int max_out,
    double* out_xyrvv,
    float* static_ranges_out,
    int* out_n_clusters,
    int* out_n_tracks,
    int* out_n_merged,
    int max_confirmed,
    double* out_confirmed,
    int* out_n_confirmed) {
  if (!h || !ranges || n_rays <= 0) return 0;
  lidar_tracker::ScanInput scan;
  scan.ranges = ranges;
  scan.n = static_cast<std::size_t>(n_rays);
  scan.angle_min = angle_min;
  scan.angle_increment = angle_increment;
  scan.time_increment = time_increment;
  scan.scan_time = scan_time;
  scan.range_min = range_min;
  scan.range_max = range_max;
  scan.stamp_s = stamp_s;
  const auto odom_from_base =
      lidar_tracker::transform_from_quat_xyz(oqx, oqy, oqz, oqw, ox, oy, oz);
  lidar_tracker::Twist2 tw;
  tw.vx = vx;
  tw.vy = vy;
  tw.wz = wz;
  tw.valid = twist_valid != 0;
  const auto out = h->core.process(scan, odom_from_base, tw);
  if (static_ranges_out) {
    const int ncopy = std::min(n_rays, static_cast<int>(out.static_ranges.size()));
    for (int i = 0; i < ncopy; ++i) static_ranges_out[i] = out.static_ranges[static_cast<std::size_t>(i)];
    for (int i = ncopy; i < n_rays; ++i) {
      static_ranges_out[i] = std::numeric_limits<float>::infinity();
    }
  }
  if (out_n_clusters) *out_n_clusters = out.n_clusters;
  if (out_n_tracks) *out_n_tracks = out.n_tracks;
  if (out_n_merged) *out_n_merged = out.n_merged_pairs;
  const int n = std::min(max_out, static_cast<int>(out.published.size()));
  if (out_xyrvv) {
    for (int i = 0; i < n; ++i) {
      const auto& p = out.published[static_cast<std::size_t>(i)];
      out_xyrvv[i * 5 + 0] = p.x;
      out_xyrvv[i * 5 + 1] = p.y;
      out_xyrvv[i * 5 + 2] = p.radius;
      out_xyrvv[i * 5 + 3] = p.vx;
      out_xyrvv[i * 5 + 4] = p.vy;
    }
  }
  const int nc = std::min(max_confirmed, static_cast<int>(out.all_confirmed.size()));
  if (out_n_confirmed) *out_n_confirmed = nc;
  if (out_confirmed) {
    for (int i = 0; i < nc; ++i) {
      const auto& p = out.all_confirmed[static_cast<std::size_t>(i)];
      out_confirmed[i * 9 + 0] = static_cast<double>(p.id);
      out_confirmed[i * 9 + 1] = p.x;
      out_confirmed[i * 9 + 2] = p.y;
      out_confirmed[i * 9 + 3] = p.radius;
      out_confirmed[i * 9 + 4] = p.vx;
      out_confirmed[i * 9 + 5] = p.vy;
      out_confirmed[i * 9 + 6] = p.speed;
      out_confirmed[i * 9 + 7] = p.p_moving;
      out_confirmed[i * 9 + 8] = p.disp_m;
    }
  }
  return n;
}

int tracker_process_scan(
    TrackerHandle* h,
    double stamp_s,
    int n_rays,
    const float* ranges,
    double angle_min,
    double angle_increment,
    double time_increment,
    double scan_time,
    double range_min,
    double range_max,
    double ox, double oy, double oz,
    double oqx, double oqy, double oqz, double oqw,
    double vx, double vy, double wz,
    int twist_valid,
    int max_out,
    double* out_xyrvv,
    float* static_ranges_out,
    int* out_n_clusters,
    int* out_n_tracks,
    int* out_n_merged) {
  return tracker_process_scan_ex(
      h, stamp_s, n_rays, ranges, angle_min, angle_increment, time_increment, scan_time,
      range_min, range_max, ox, oy, oz, oqx, oqy, oqz, oqw, vx, vy, wz, twist_valid, max_out,
      out_xyrvv, static_ranges_out, out_n_clusters, out_n_tracks, out_n_merged, 0, nullptr,
      nullptr);
}
