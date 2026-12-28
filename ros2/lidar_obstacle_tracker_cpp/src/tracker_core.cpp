// Apache-2.0
#include "lidar_obstacle_tracker/tracker_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace lidar_tracker {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDietmayerD0 = 0.10;
constexpr double kDietmayerLam = 10.0 * kPi / 180.0;
constexpr std::size_t kMinPts = 3;
constexpr std::size_t kMaxPts = 120;
constexpr double kMinChord = 0.08;
constexpr double kMaxChord = 0.90;
constexpr double kQStatic = 0.004;
constexpr double kQAccel = 1.2;
constexpr double kRMeas = 0.05 * 0.05;
constexpr double kMahaGate = 9.21;
constexpr double kEuclidGate = 0.70;
constexpr double kDispWindowS = 0.60;

std::vector<std::pair<std::size_t, std::size_t>> hungarian_min_cost(
    const std::vector<double>& cost, std::size_t n_rows, std::size_t n_cols) {
  std::vector<std::pair<std::size_t, std::size_t>> pairs;
  if (n_rows == 0 || n_cols == 0) return pairs;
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
    std::vector<char> used(n + 1, 0);
    do {
      used[j0] = 1;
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

}  // namespace

Transform3 transform_from_quat_xyz(
    double qx, double qy, double qz, double qw, double tx, double ty, double tz) {
  Transform3 T;
  const double xx = qx * qx, yy = qy * qy, zz = qz * qz;
  const double xy = qx * qy, xz = qx * qz, yz = qy * qz;
  const double wx = qw * qx, wy = qw * qy, wz = qw * qz;
  T.R[0] = 1.0 - 2.0 * (yy + zz);
  T.R[1] = 2.0 * (xy - wz);
  T.R[2] = 2.0 * (xz + wy);
  T.R[3] = 2.0 * (xy + wz);
  T.R[4] = 1.0 - 2.0 * (xx + zz);
  T.R[5] = 2.0 * (yz - wx);
  T.R[6] = 2.0 * (xz - wy);
  T.R[7] = 2.0 * (yz + wx);
  T.R[8] = 1.0 - 2.0 * (xx + yy);
  T.t[0] = tx;
  T.t[1] = ty;
  T.t[2] = tz;
  return T;
}

Transform3 multiply(const Transform3& a, const Transform3& b) {
  Transform3 o;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      o.R[r * 3 + c] = a.R[r * 3 + 0] * b.R[0 * 3 + c] + a.R[r * 3 + 1] * b.R[1 * 3 + c] +
                       a.R[r * 3 + 2] * b.R[2 * 3 + c];
    }
    o.t[r] = a.R[r * 3 + 0] * b.t[0] + a.R[r * 3 + 1] * b.t[1] + a.R[r * 3 + 2] * b.t[2] + a.t[r];
  }
  return o;
}

void apply(const Transform3& T, double x, double y, double z, double out[3]) {
  out[0] = T.R[0] * x + T.R[1] * y + T.R[2] * z + T.t[0];
  out[1] = T.R[3] * x + T.R[4] * y + T.R[5] * z + T.t[1];
  out[2] = T.R[6] * x + T.R[7] * y + T.R[8] * z + T.t[2];
}

LidarObstacleTrackerCore::LidarObstacleTrackerCore(TrackerParams params) : params_(params) {}

void LidarObstacleTrackerCore::set_params(const TrackerParams& params) { params_ = params; }

void LidarObstacleTrackerCore::set_base_from_laser(const Transform3& base_from_laser) {
  base_from_laser_ = base_from_laser;
}

void LidarObstacleTrackerCore::reset() {
  tracks_.clear();
  next_id_ = 1;
  has_stamp_ = false;
  last_stamp_s_ = 0.0;
  frames_ = 0;
}

void LidarObstacleTrackerCore::combine(ImmTrack& tr) {
  tr.x = tr.mu[0] * tr.xs[0] + tr.mu[1] * tr.xc[0];
  tr.y = tr.mu[0] * tr.xs[1] + tr.mu[1] * tr.xc[1];
  // Static-mode velocity is identically zero, so the IMM mixture is mu[1] * v_cv.
  // A walker with mu[1] ~= 0.88 then reads 12% slow. Once the moving mode is the
  // majority, publish the CV-mode velocity. Below that, keep the mixture so a
  // static residual does not become a published speed.
  if (tr.mu[1] >= 0.50) {
    tr.vx = tr.xc[2];
    tr.vy = tr.xc[3];
  } else {
    tr.vx = tr.mu[1] * tr.xc[2];
    tr.vy = tr.mu[1] * tr.xc[3];
  }
}

void LidarObstacleTrackerCore::imm_predict(ImmTrack& tr, double dt) {
  // Static mode: position random walk.
  tr.Ps[0] += kQStatic;
  tr.Ps[3] += kQStatic;

  // CV mode.
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  const double dt4 = dt2 * dt2;
  double Fxc[4] = {
      tr.xc[0] + dt * tr.xc[2],
      tr.xc[1] + dt * tr.xc[3],
      tr.xc[2],
      tr.xc[3]};
  double FP[16]{};
  // P = F P F^T + Q, F is CV.
  double P[16];
  for (int i = 0; i < 16; ++i) P[i] = tr.Pc[i];
  // FP = F P
  for (int c = 0; c < 4; ++c) {
    FP[0 * 4 + c] = P[0 * 4 + c] + dt * P[2 * 4 + c];
    FP[1 * 4 + c] = P[1 * 4 + c] + dt * P[3 * 4 + c];
    FP[2 * 4 + c] = P[2 * 4 + c];
    FP[3 * 4 + c] = P[3 * 4 + c];
  }
  double Pn[16]{};
  for (int r = 0; r < 4; ++r) {
    Pn[r * 4 + 0] = FP[r * 4 + 0] + dt * FP[r * 4 + 2];
    Pn[r * 4 + 1] = FP[r * 4 + 1] + dt * FP[r * 4 + 3];
    Pn[r * 4 + 2] = FP[r * 4 + 2];
    Pn[r * 4 + 3] = FP[r * 4 + 3];
  }
  Pn[0] += 0.25 * dt4 * kQAccel;
  Pn[2] += 0.5 * dt3 * kQAccel;
  Pn[5] += 0.25 * dt4 * kQAccel;
  Pn[7] += 0.5 * dt3 * kQAccel;
  Pn[8] += 0.5 * dt3 * kQAccel;
  Pn[10] += dt2 * kQAccel;
  Pn[13] += 0.5 * dt3 * kQAccel;
  Pn[15] += dt2 * kQAccel;
  for (int i = 0; i < 4; ++i) tr.xc[i] = Fxc[i];
  for (int i = 0; i < 16; ++i) tr.Pc[i] = Pn[i];
  combine(tr);
}

double LidarObstacleTrackerCore::imm_update(ImmTrack& tr, double zx, double zy) {
  // Mix first using current mode probs (already predicted independently).
  // Static update.
  const double ss00 = tr.Ps[0] + kRMeas;
  const double ss01 = tr.Ps[1];
  const double ss11 = tr.Ps[3] + kRMeas;
  const double sdet = ss00 * ss11 - ss01 * ss01;
  double like_s = 1.0e-12;
  if (sdet > 1.0e-12) {
    const double inv00 = ss11 / sdet;
    const double inv01 = -ss01 / sdet;
    const double inv11 = ss00 / sdet;
    const double ex = zx - tr.xs[0];
    const double ey = zy - tr.xs[1];
    const double maha = ex * (inv00 * ex + inv01 * ey) + ey * (inv01 * ex + inv11 * ey);
    like_s = std::exp(-0.5 * maha) / std::sqrt(std::max(sdet, 1.0e-12));
    const double k00 = tr.Ps[0] * inv00 + tr.Ps[1] * inv01;
    const double k01 = tr.Ps[0] * inv01 + tr.Ps[1] * inv11;
    const double k10 = tr.Ps[2] * inv00 + tr.Ps[3] * inv01;
    const double k11 = tr.Ps[2] * inv01 + tr.Ps[3] * inv11;
    tr.xs[0] += k00 * ex + k01 * ey;
    tr.xs[1] += k10 * ex + k11 * ey;
    const double p00 = tr.Ps[0], p01 = tr.Ps[1], p10 = tr.Ps[2], p11 = tr.Ps[3];
    tr.Ps[0] = (1.0 - k00) * p00 - k01 * p10;
    tr.Ps[1] = (1.0 - k00) * p01 - k01 * p11;
    tr.Ps[2] = -k10 * p00 + (1.0 - k11) * p10;
    tr.Ps[3] = -k10 * p01 + (1.0 - k11) * p11;
  }

  // CV update (position measurement).
  const double cs00 = tr.Pc[0] + kRMeas;
  const double cs01 = tr.Pc[1];
  const double cs11 = tr.Pc[5] + kRMeas;
  const double cdet = cs00 * cs11 - cs01 * cs01;
  double like_c = 1.0e-12;
  if (cdet > 1.0e-12) {
    const double inv00 = cs11 / cdet;
    const double inv01 = -cs01 / cdet;
    const double inv11 = cs00 / cdet;
    const double ex = zx - tr.xc[0];
    const double ey = zy - tr.xc[1];
    const double maha = ex * (inv00 * ex + inv01 * ey) + ey * (inv01 * ex + inv11 * ey);
    like_c = std::exp(-0.5 * maha) / std::sqrt(std::max(cdet, 1.0e-12));
    double K[4][2];
    for (int r = 0; r < 4; ++r) {
      const double p0 = tr.Pc[r * 4 + 0];
      const double p1 = tr.Pc[r * 4 + 1];
      K[r][0] = p0 * inv00 + p1 * inv01;
      K[r][1] = p0 * inv01 + p1 * inv11;
    }
    if (tr.update_count <= 2) {
      K[2][0] *= 0.40;
      K[2][1] *= 0.40;
      K[3][0] *= 0.40;
      K[3][1] *= 0.40;
    }
    for (int r = 0; r < 4; ++r) {
      tr.xc[r] += K[r][0] * ex + K[r][1] * ey;
    }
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
        for (int j = 0; j < 4; ++j) acc += IKH[r][j] * tr.Pc[j * 4 + c];
        tmp[r][c] = acc;
      }
    }
    double Pnew[16]{};
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        double acc = 0.0;
        for (int j = 0; j < 4; ++j) acc += tmp[r][j] * IKH[c][j];
        acc += (K[r][0] * K[c][0] + K[r][1] * K[c][1]) * kRMeas;
        Pnew[r * 4 + c] = acc;
      }
    }
    for (int i = 0; i < 16; ++i) tr.Pc[i] = Pnew[i];
  }

  // Mode probability update. Static is the default; CV must earn probability
  // with a better likelihood and a non-trivial speed.
  const double prior0 = 0.97 * tr.mu[0] + 0.18 * tr.mu[1];
  const double prior1 = 0.03 * tr.mu[0] + 0.82 * tr.mu[1];
  double m0 = prior0 * like_s;
  double m1 = prior1 * like_c;
  const double spd = std::hypot(tr.xc[2], tr.xc[3]);
  if (spd < 0.08) {
    m1 *= 0.25;
  }
  const double z = m0 + m1;
  if (z > 1.0e-18) {
    tr.mu[0] = m0 / z;
    tr.mu[1] = m1 / z;
  }
  combine(tr);
  return std::max(like_s, like_c);
}

double LidarObstacleTrackerCore::net_disp(const ImmTrack& tr, double window_s) {
  if (tr.hist.size() < 2) return 0.0;
  const double t1 = tr.hist.back()[0];
  std::size_t i0 = 0;
  for (std::size_t i = 0; i < tr.hist.size(); ++i) {
    if (t1 - tr.hist[i][0] <= window_s) {
      i0 = i;
      break;
    }
  }
  return std::hypot(tr.hist.back()[1] - tr.hist[i0][1], tr.hist.back()[2] - tr.hist[i0][2]);
}

void LidarObstacleTrackerCore::deskew_and_project(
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
    bool& deskew_applied) {
  xo.clear();
  yo.clear();
  xb.clear();
  yb.clear();
  rv.clear();
  idx.clear();
  // /scan_static starts as the original scan. Tracking range limits must not
  // erase far or unscored returns that Nav2 still needs.
  static_ranges.assign(scan.ranges, scan.ranges + scan.n);
  deskew_applied = false;

  const double rmin = std::max(params_.range_min, scan.range_min);
  const double rmax = (scan.range_max > 0.0) ? std::min(params_.range_max, scan.range_max) : params_.range_max;
  const bool do_deskew = params_.enable_scan_deskew && twist.valid;
  deskew_applied = do_deskew;

  for (std::size_t i = 0; i < scan.n; ++i) {
    const double r = static_cast<double>(scan.ranges[i]);
    if (!std::isfinite(r) || r < rmin || r > rmax) continue;
    const double ang = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const double xl = r * std::cos(ang);
    const double yl = r * std::sin(ang);
    double pb[3];
    apply(base_from_laser_, xl, yl, 0.0, pb);
    if (std::abs(pb[0]) < params_.self_mask_x && std::abs(pb[1]) < params_.self_mask_y) {
      continue;
    }

    Transform3 odom_from_base_i = odom_from_base;
    if (do_deskew) {
      double dt_i = 0.0;
      if (scan.time_increment > 0.0) {
        dt_i = static_cast<double>(i) * scan.time_increment;
      } else if (scan.scan_time > 0.0 && scan.n > 1) {
        dt_i = scan.scan_time * static_cast<double>(i) / static_cast<double>(scan.n - 1);
      }
      // Body twist integrated in the scan-stamp base frame, then expressed in odom.
      const double dx_b = twist.vx * dt_i;
      const double dy_b = twist.vy * dt_i;
      const double dyaw = twist.wz * dt_i;
      const double c = std::cos(dyaw);
      const double s = std::sin(dyaw);
      Transform3 base0_from_base_i;
      base0_from_base_i.R[0] = c;
      base0_from_base_i.R[1] = -s;
      base0_from_base_i.R[3] = s;
      base0_from_base_i.R[4] = c;
      base0_from_base_i.t[0] = dx_b;
      base0_from_base_i.t[1] = dy_b;
      odom_from_base_i = multiply(odom_from_base, base0_from_base_i);
    }
    double po[3];
    apply(odom_from_base_i, pb[0], pb[1], pb[2], po);
    idx.push_back(i);
    rv.push_back(r);
    xb.push_back(pb[0]);
    yb.push_back(pb[1]);
    xo.push_back(po[0]);
    yo.push_back(po[1]);
  }
}

void LidarObstacleTrackerCore::cluster(
    const ScanInput& scan,
    const std::vector<std::size_t>& idx,
    const std::vector<double>& rv,
    const std::vector<double>& xo,
    const std::vector<double>& yo,
    const Transform3& odom_from_base,
    std::vector<Cluster>& dets) {
  dets.clear();
  const std::size_t m = idx.size();
  if (m < kMinPts) return;
  const double abs_inc = std::abs(scan.angle_increment);
  if (abs_inc < 1.0e-9) return;

  std::vector<std::vector<std::size_t>> clusters;
  std::vector<std::size_t> cur;
  cur.push_back(0);
  for (std::size_t k = 1; k < m; ++k) {
    const double dtheta = static_cast<double>(idx[k] - idx[k - 1]) * abs_inc;
    const double d_euclid = std::hypot(xo[k] - xo[k - 1], yo[k] - yo[k - 1]);
    bool split = true;
    if (dtheta > 0.0 && dtheta < 0.85 * kDietmayerLam) {
      const double denom = std::sin(std::max(kDietmayerLam - dtheta, 1.0e-4));
      const double thresh = kDietmayerD0 + std::min(rv[k - 1], rv[k]) * std::sin(dtheta) / denom;
      split = (d_euclid > thresh);
    }
    if (split) {
      clusters.push_back(std::move(cur));
      cur.clear();
    }
    cur.push_back(k);
  }
  clusters.push_back(std::move(cur));

  const double scan_span = static_cast<double>(scan.n) * abs_inc;
  if (clusters.size() >= 2 && scan_span >= (2.0 * kPi - 5.0 * abs_inc)) {
    const std::size_t wrap_didx = (scan.n - idx.back()) + idx.front();
    const double wrap_dth = static_cast<double>(wrap_didx) * abs_inc;
    if (wrap_dth > 0.0 && wrap_dth < 0.85 * kDietmayerLam) {
      const double w_thresh =
          kDietmayerD0 + std::min(rv.back(), rv.front()) * std::sin(wrap_dth) /
                             std::sin(kDietmayerLam - wrap_dth);
      const double w_dist = std::hypot(xo.front() - xo.back(), yo.front() - yo.back());
      if (w_dist <= w_thresh) {
        auto& last_c = clusters.back();
        last_c.insert(last_c.end(), clusters.front().begin(), clusters.front().end());
        clusters.front() = std::move(last_c);
        clusters.pop_back();
      }
    }
  }

  const double lx = odom_from_base.t[0];
  const double ly = odom_from_base.t[1];
  for (const auto& c_idx : clusters) {
    const std::size_t nc = c_idx.size();
    if (nc < kMinPts || nc > kMaxPts) continue;
    const double xs = xo[c_idx.front()], ys = yo[c_idx.front()];
    const double xe = xo[c_idx.back()], ye = yo[c_idx.back()];
    const double w = std::hypot(xe - xs, ye - ys);
    if (w < kMinChord || w > kMaxChord) continue;
    double mean_x = 0.0, mean_y = 0.0, max_r = 0.0;
    for (std::size_t k : c_idx) {
      mean_x += xo[k];
      mean_y += yo[k];
      if (rv[k] > max_r) max_r = rv[k];
    }
    mean_x /= static_cast<double>(nc);
    mean_y /= static_cast<double>(nc);
    if (max_r > (params_.range_max - 0.15) && nc < 8U) continue;

    const double rx = mean_x - lx;
    const double ry = mean_y - ly;
    const double rnorm = std::hypot(rx, ry);
    if (rnorm < 1.0e-6) continue;
    const double urx = rx / rnorm, ury = ry / rnorm;
    const double inv_w = 1.0 / std::max(w, 1.0e-9);
    const double uchx = (xe - xs) * inv_w, uchy = (ye - ys) * inv_w;
    double max_perp = 0.0;
    for (std::size_t k : c_idx) {
      const double perp = std::abs((xo[k] - xs) * (-uchy) + (yo[k] - ys) * uchx);
      if (perp > max_perp) max_perp = perp;
    }
    if (nc >= 5) {
      if (w > 0.16 && max_perp < 0.018) continue;
      const double mid_x = 0.5 * (xs + xe), mid_y = 0.5 * (ys + ye);
      if ((mean_x - mid_x) * urx + (mean_y - mid_y) * ury > 0.025) continue;
    }
    // Track the cluster mean. The old sensor-facing radius offset walked with
    // viewpoint and injected phantom velocity when the robot yawed.
    double r_hat = 0.5 * w;
    r_hat = std::clamp(std::max(r_hat, 0.5 * max_perp + 0.08), 0.15, 0.40);
    dets.push_back(Cluster{mean_x, mean_y, r_hat, w, nc});
  }
}

void LidarObstacleTrackerCore::predict(double dt) {
  for (auto& tr : tracks_) {
    imm_predict(tr, dt);
  }
}

void LidarObstacleTrackerCore::associate_and_update(
    const std::vector<Cluster>& dets, double stamp_s) {
  const std::size_t nt = tracks_.size();
  const std::size_t nd = dets.size();
  std::vector<char> matched_t(nt, 0), matched_d(nd, 0);
  if (nt > 0 && nd > 0) {
    constexpr double kBig = 1.0e6;
    std::vector<double> cost(nt * nd, kBig);
    for (std::size_t ti = 0; ti < nt; ++ti) {
      const auto& tr = tracks_[ti];
      for (std::size_t di = 0; di < nd; ++di) {
        const double dx = dets[di].cx - tr.x;
        const double dy = dets[di].cy - tr.y;
        const double eu = std::hypot(dx, dy);
        if (eu > kEuclidGate) continue;
        const double s00 = tr.Pc[0] + kRMeas;
        const double s01 = tr.Pc[1];
        const double s11 = tr.Pc[5] + kRMeas;
        const double det = s00 * s11 - s01 * s01;
        if (det <= 1.0e-12) continue;
        const double inv00 = s11 / det;
        const double inv01 = -s01 / det;
        const double inv11 = s00 / det;
        const double maha = dx * (inv00 * dx + inv01 * dy) + dy * (inv01 * dx + inv11 * dy);
        if (maha <= kMahaGate) cost[ti * nd + di] = maha;
      }
    }
    for (const auto& pr : hungarian_min_cost(cost, nt, nd)) {
      if (cost[pr.first * nd + pr.second] < 0.5 * kBig) {
        matched_t[pr.first] = 1;
        matched_d[pr.second] = 1;
        auto& tr = tracks_[pr.first];
        const auto& det = dets[pr.second];
        imm_update(tr, det.cx, det.cy);
        tr.hits += 1;
        tr.misses = 0;
        tr.update_count += 1;
        if (det.chord >= 0.20) {
          tr.radius = 0.7 * tr.radius + 0.3 * det.radius;
        }
        if (!tr.confirmed && tr.hits >= params_.confirm_hits && det.chord >= params_.confirm_min_chord) {
          tr.confirmed = true;
        }
        tr.hist.push_back({stamp_s, tr.x, tr.y});
        if (tr.hist.size() > 40) tr.hist.erase(tr.hist.begin());
      }
    }
  }
  for (std::size_t ti = 0; ti < nt; ++ti) {
    if (!matched_t[ti]) tracks_[ti].misses += 1;
  }
  birth(dets, matched_d, stamp_s);
}

void LidarObstacleTrackerCore::birth(
    const std::vector<Cluster>& dets, const std::vector<char>& matched_d, double stamp_s) {
  for (std::size_t di = 0; di < dets.size(); ++di) {
    if (matched_d[di]) continue;
    if (tracks_.size() >= params_.max_tracks) {
      std::size_t worst = tracks_.size();
      int worst_miss = -1;
      for (std::size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (tracks_[ti].confirmed) continue;
        if (tracks_[ti].misses > worst_miss) {
          worst_miss = tracks_[ti].misses;
          worst = ti;
        }
      }
      if (worst >= tracks_.size()) continue;
      tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(worst));
    }
    ImmTrack tr;
    tr.id = next_id_++;
    tr.xs[0] = dets[di].cx;
    tr.xs[1] = dets[di].cy;
    tr.xc[0] = dets[di].cx;
    tr.xc[1] = dets[di].cy;
    tr.xc[2] = 0.0;
    tr.xc[3] = 0.0;
    tr.Pc[0] = 0.05 * 0.05;
    tr.Pc[5] = 0.05 * 0.05;
    tr.Pc[10] = 0.6 * 0.6;
    tr.Pc[15] = 0.6 * 0.6;
    tr.radius = dets[di].radius;
    tr.birth_x = dets[di].cx;
    tr.birth_y = dets[di].cy;
    tr.x = dets[di].cx;
    tr.y = dets[di].cy;
    tr.hist.push_back({stamp_s, tr.x, tr.y});
    tracks_.push_back(tr);
  }
}

void LidarObstacleTrackerCore::prune() {
  std::vector<ImmTrack> keep;
  keep.reserve(tracks_.size());
  for (auto& tr : tracks_) {
    if (tr.misses <= params_.max_misses) keep.push_back(std::move(tr));
  }
  tracks_.swap(keep);
}

void LidarObstacleTrackerCore::merge_legs(ProcessOutput& out) {
  const double dmax = params_.leg_merge_dist_m;
  std::vector<char> dead(tracks_.size(), 0);
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    if (dead[i] || !tracks_[i].confirmed) continue;
    for (std::size_t j = i + 1; j < tracks_.size(); ++j) {
      if (dead[j] || !tracks_[j].confirmed) continue;
      const double d = std::hypot(tracks_[i].x - tracks_[j].x, tracks_[i].y - tracks_[j].y);
      if (d > dmax) continue;
      const double dv = std::hypot(tracks_[i].vx - tracks_[j].vx, tracks_[i].vy - tracks_[j].vy);
      const double si = std::hypot(tracks_[i].vx, tracks_[i].vy);
      const double sj = std::hypot(tracks_[j].vx, tracks_[j].vy);
      const bool vel_ok = (dv < 0.45) || (si < 0.20) || (sj < 0.20);
      if (!vel_ok) continue;
      // Keep i, absorb j. Combined enclosing circle and mass-weighted velocity.
      const double wi = std::max(1, tracks_[i].hits);
      const double wj = std::max(1, tracks_[j].hits);
      const double w = wi + wj;
      const double nx = (wi * tracks_[i].x + wj * tracks_[j].x) / w;
      const double ny = (wi * tracks_[i].y + wj * tracks_[j].y) / w;
      const double nvx = (wi * tracks_[i].vx + wj * tracks_[j].vx) / w;
      const double nvy = (wi * tracks_[i].vy + wj * tracks_[j].vy) / w;
      const double ri = tracks_[i].radius + std::hypot(tracks_[i].x - nx, tracks_[i].y - ny);
      const double rj = tracks_[j].radius + std::hypot(tracks_[j].x - nx, tracks_[j].y - ny);
      tracks_[i].x = nx;
      tracks_[i].y = ny;
      tracks_[i].vx = nvx;
      tracks_[i].vy = nvy;
      tracks_[i].xs[0] = nx;
      tracks_[i].xs[1] = ny;
      tracks_[i].xc[0] = nx;
      tracks_[i].xc[1] = ny;
      tracks_[i].xc[2] = nvx;
      tracks_[i].xc[3] = nvy;
      tracks_[i].radius = std::clamp(std::max(ri, rj), 0.15, 0.55);
      tracks_[i].mu[1] = std::max(tracks_[i].mu[1], tracks_[j].mu[1]);
      tracks_[i].mu[0] = 1.0 - tracks_[i].mu[1];
      tracks_[i].hits = std::max(tracks_[i].hits, tracks_[j].hits);
      dead[j] = 1;
      out.n_merged_pairs += 1;
    }
  }
  std::vector<ImmTrack> keep;
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    if (!dead[i]) keep.push_back(std::move(tracks_[i]));
  }
  tracks_.swap(keep);
}

void LidarObstacleTrackerCore::publish(ProcessOutput& out) {
  out.published.clear();
  out.all_confirmed.clear();
  std::vector<PublishedTrack> cand;
  for (auto& tr : tracks_) {
    if (!tr.confirmed) continue;
    double spd = std::hypot(tr.vx, tr.vy);
    const double disp = net_disp(tr, kDispWindowS);
    double vx = tr.vx;
    double vy = tr.vy;
    // Birth and viewpoint jitter can spike KF speed. Require net travel.
    if (disp < params_.min_publish_disp_m || tr.hits < 10) {
      spd = 0.0;
      vx = 0.0;
      vy = 0.0;
    }
    PublishedTrack p;
    p.id = tr.id;
    p.x = tr.x;
    p.y = tr.y;
    p.radius = tr.radius;
    p.vx = vx;
    p.vy = vy;
    p.speed = spd;
    p.p_moving = tr.mu[1];
    p.disp_m = disp;
    out.all_confirmed.push_back(p);
    const bool moving = (tr.mu[1] >= params_.move_prob_thresh) &&
                        (spd >= params_.dyn_speed_thresh) &&
                        (disp >= params_.min_publish_disp_m);
    if (!moving) continue;
    if (p.speed > params_.max_pub_speed) {
      const double sc = params_.max_pub_speed / p.speed;
      p.vx *= sc;
      p.vy *= sc;
      p.speed = params_.max_pub_speed;
    }
    cand.push_back(p);
  }
  std::sort(cand.begin(), cand.end(), [](const PublishedTrack& a, const PublishedTrack& b) {
    return a.speed > b.speed;
  });
  if (cand.size() > params_.max_publish) cand.resize(params_.max_publish);
  out.published = std::move(cand);
}

void LidarObstacleTrackerCore::mask_static_scan(
    const ScanInput& scan,
    const Transform3& odom_from_base,
    const Twist2& twist,
    ProcessOutput& out) {
  if (out.static_ranges.size() != scan.n) {
    out.static_ranges.assign(scan.ranges, scan.ranges + scan.n);
  }
  // Erase only movers that go out on /mpc/dynamic_obstacles in this frame. Everyone else has to stay visible to the
  // costmap, or they would be missing from both topics.
  std::vector<const PublishedTrack*> movers;
  for (const auto& tr : out.published) {
    if (tr.p_moving >= params_.mask_p_moving && tr.speed >= params_.mask_speed_mps) {
      movers.push_back(&tr);
    }
  }
  if (movers.empty()) return;

  const bool do_deskew = params_.enable_scan_deskew && twist.valid;
  for (std::size_t i = 0; i < scan.n; ++i) {
    const float rf = out.static_ranges[i];
    if (!std::isfinite(rf) || rf < 0.08f) continue;
    const double r = static_cast<double>(rf);
    const double ang = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    double pb[3];
    apply(base_from_laser_, r * std::cos(ang), r * std::sin(ang), 0.0, pb);
    Transform3 T = odom_from_base;
    if (do_deskew) {
      double dt_i = 0.0;
      if (scan.time_increment > 0.0) {
        dt_i = static_cast<double>(i) * scan.time_increment;
      } else if (scan.scan_time > 0.0 && scan.n > 1) {
        dt_i = scan.scan_time * static_cast<double>(i) / static_cast<double>(scan.n - 1);
      }
      const double dyaw = twist.wz * dt_i;
      Transform3 d;
      d.R[0] = std::cos(dyaw);
      d.R[1] = -std::sin(dyaw);
      d.R[3] = std::sin(dyaw);
      d.R[4] = std::cos(dyaw);
      d.t[0] = twist.vx * dt_i;
      d.t[1] = twist.vy * dt_i;
      T = multiply(odom_from_base, d);
    }
    double po[3];
    apply(T, pb[0], pb[1], pb[2], po);
    for (const PublishedTrack* tr : movers) {
      const double rad = tr->radius + params_.static_mask_pad_m;
      if (std::hypot(po[0] - tr->x, po[1] - tr->y) <= rad) {
        out.static_ranges[i] = std::numeric_limits<float>::infinity();
        break;
      }
    }
  }
}

ProcessOutput LidarObstacleTrackerCore::process(
    const ScanInput& scan, const Transform3& odom_from_base, const Twist2& twist) {
  ProcessOutput out;
  double dt = 0.05;
  if (has_stamp_) {
    dt = scan.stamp_s - last_stamp_s_;
    if (dt <= 1.0e-4 || dt > 1.0) {
      if (dt < -0.1 || dt > 2.0) tracks_.clear();
      dt = 0.05;
    }
  }
  has_stamp_ = true;
  last_stamp_s_ = scan.stamp_s;
  ++frames_;

  std::vector<double> xo, yo, xb, yb, rv;
  std::vector<std::size_t> idx;
  deskew_and_project(
      scan, odom_from_base, twist, xo, yo, xb, yb, rv, idx, out.static_ranges, out.deskew_applied);

  std::vector<Cluster> dets;
  cluster(scan, idx, rv, xo, yo, odom_from_base, dets);
  // Merge leg-like detections before association so a person is one measurement.
  {
    std::vector<char> used(dets.size(), 0);
    std::vector<Cluster> merged;
    for (std::size_t i = 0; i < dets.size(); ++i) {
      if (used[i]) continue;
      Cluster acc = dets[i];
      int n = 1;
      for (std::size_t j = i + 1; j < dets.size(); ++j) {
        if (used[j]) continue;
        const double d = std::hypot(dets[j].cx - acc.cx, dets[j].cy - acc.cy);
        if (d <= params_.leg_merge_dist_m) {
          acc.cx = (acc.cx * n + dets[j].cx) / (n + 1);
          acc.cy = (acc.cy * n + dets[j].cy) / (n + 1);
          acc.radius = std::clamp(std::max(acc.radius, dets[j].radius) + 0.5 * d, 0.15, 0.55);
          acc.chord = std::max(acc.chord, dets[j].chord);
          acc.n_pts += dets[j].n_pts;
          used[j] = 1;
          ++n;
          ++out.n_merged_pairs;
        }
      }
      used[i] = 1;
      merged.push_back(acc);
    }
    dets.swap(merged);
  }
  out.n_clusters = static_cast<int>(dets.size());

  predict(dt);
  associate_and_update(dets, scan.stamp_s);
  prune();
  merge_legs(out);
  out.n_tracks = static_cast<int>(tracks_.size());
  publish(out);
  mask_static_scan(scan, odom_from_base, twist, out);
  return out;
}

}  // namespace lidar_tracker
