// Apache-2.0
// ROS-free 2D LiDAR obstacle tracker core. The ROS node, unit tests, and
// bag-replay harness all call this library.
#ifndef LIDAR_OBSTACLE_TRACKER_TRACKER_CORE_HPP_
#define LIDAR_OBSTACLE_TRACKER_TRACKER_CORE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace lidar_tracker {

struct Transform3 {
  // Row-major rotation and translation: p_out = R * p_in + t
  double R[9]{1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3]{0, 0, 0};
};

struct Twist2 {
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
  bool valid{false};
};

struct ScanInput {
  const float* ranges{nullptr};
  std::size_t n{0};
  double angle_min{0.0};
  double angle_increment{0.0};
  double time_increment{0.0};
  double scan_time{0.0};
  double range_min{0.0};
  double range_max{0.0};
  double stamp_s{0.0};
};

struct TrackerParams {
  double range_min{0.25};
  double range_max{5.0};
  double self_mask_x{0.35};
  double self_mask_y{0.27};
  bool enable_scan_deskew{true};
  double move_prob_thresh{0.55};
  double dyn_speed_thresh{0.12};
  double min_publish_disp_m{0.28};
  double leg_merge_dist_m{0.48};
  double static_mask_pad_m{0.25};
  double mask_p_moving{0.60};
  double mask_speed_mps{0.25};
  double max_pub_speed{1.2};
  int confirm_hits{3};
  double confirm_min_chord{0.15};
  int max_misses{5};
  std::size_t max_tracks{64};
  std::size_t max_publish{8};
};

struct PublishedTrack {
  int id{0};
  double x{0.0};
  double y{0.0};
  double radius{0.25};
  double vx{0.0};
  double vy{0.0};
  double speed{0.0};
  double p_moving{0.0};
  double disp_m{0.0};
};

struct ProcessOutput {
  std::vector<PublishedTrack> published;
  std::vector<PublishedTrack> all_confirmed;
  std::vector<float> static_ranges;
  int n_clusters{0};
  int n_tracks{0};
  int n_merged_pairs{0};
  bool deskew_applied{false};
};

Transform3 transform_from_quat_xyz(
    double qx, double qy, double qz, double qw, double tx, double ty, double tz);

Transform3 multiply(const Transform3& a_from_b, const Transform3& b_from_c);

void apply(const Transform3& T, double x, double y, double z, double out[3]);

class LidarObstacleTrackerCore {
 public:
  explicit LidarObstacleTrackerCore(TrackerParams params = {});

  void set_params(const TrackerParams& params);
  const TrackerParams& params() const { return params_; }
  void set_base_from_laser(const Transform3& base_from_laser);
  void reset();

  ProcessOutput process(
      const ScanInput& scan, const Transform3& odom_from_base, const Twist2& twist);

  std::uint64_t frames() const { return frames_; }

 private:
  struct Cluster {
    double cx{0.0};
    double cy{0.0};
    double radius{0.25};
    double chord{0.0};
    std::size_t n_pts{0};
  };

  struct ImmTrack {
    int id{0};
    // Mode 0 static: [x, y]
    double xs[2]{0.0, 0.0};
    double Ps[4]{0.05 * 0.05, 0, 0, 0.05 * 0.05};
    // Mode 1 CV: [x, y, vx, vy]
    double xc[4]{0.0, 0.0, 0.0, 0.0};
    double Pc[16]{};
    double mu[2]{0.97, 0.03};
    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    double radius{0.25};
    double birth_x{0.0};
    double birth_y{0.0};
    int hits{1};
    int misses{0};
    bool confirmed{false};
    int update_count{0};
    std::vector<std::array<double, 3>> hist;  // t, x, y
  };

  void deskew_and_project(
      const ScanInput& scan,
      const Transform3& odom_from_base,
      const Twist2& twist,
      std::vector<double>& xo,
      std::vector<double>& yo,
      std::vector<double>& xb,
      std::vector<double>& yb,
      std::vector<double>& rv,
      std::vector<std::size_t>& idx,
      std::vector<float>& static_ranges,
      bool& deskew_applied);

  void cluster(
      const ScanInput& scan,
      const std::vector<std::size_t>& idx,
      const std::vector<double>& rv,
      const std::vector<double>& xo,
      const std::vector<double>& yo,
      const Transform3& odom_from_base,
      std::vector<Cluster>& dets);

  void predict(double dt);
  void associate_and_update(const std::vector<Cluster>& dets, double stamp_s);
  void birth(const std::vector<Cluster>& dets, const std::vector<char>& matched_d, double stamp_s);
  void prune();
  void merge_legs(ProcessOutput& out);
  void publish(ProcessOutput& out);
  void mask_static_scan(
      const ScanInput& scan,
      const Transform3& odom_from_base,
      const Twist2& twist,
      ProcessOutput& out);

  static void combine(ImmTrack& tr);
  static void imm_predict(ImmTrack& tr, double dt);
  static double imm_update(ImmTrack& tr, double zx, double zy);
  static double net_disp(const ImmTrack& tr, double window_s);

  TrackerParams params_{};
  Transform3 base_from_laser_{};
  std::vector<ImmTrack> tracks_;
  int next_id_{1};
  bool has_stamp_{false};
  double last_stamp_s_{0.0};
  std::uint64_t frames_{0};
};

}  // namespace lidar_tracker

#endif  // LIDAR_OBSTACLE_TRACKER_TRACKER_CORE_HPP_
