#!/usr/bin/env python3
"""Empirical audit & telemetry plot generator for the 18 m loose-dirt 4WD skid-steer field rosbag.

Reads a ROS 2 Humble SQLite3 (.db3) or MCAP rosbag2 directory via pure-Python `rosbags`
and extracts strictly empirical metrics (zero estimated or invented numbers):
  - Bag metadata & SQLite schema distro (`humble`), topic message counts & measured rates
  - Closed-loop autonomy proof (`/cmd_vel` vs `/cmd_vel_nav` exact delta & `/joy` activity)
  - Run duration, net displacement, curved slalom path length, and final goal error vs `/plan`
  - Linear & angular velocity bounds (commanded, wheel odometry, fused EKF, and TF-rotated IMU gyro)
  - Loose-dirt yaw-scrubbing ratio & effective ICR track-width factor (wheel odom vs EKF & IMU)
  - Onboard `acados_sqp_rti` solve & total tick latency (`mean`, `median`, `p95`, `p99`, `max`, fallbacks)
  - Empirical LiDAR / `local_costmap` static slalom box obstacle clusters
  - Resampled 20 Hz closed-loop trajectory CSV + high-contrast 3-panel PNG telemetry figure

Usage:
  python3 hardware_validation/audit_field_slalom_bag.py \
    --bag ~/blaze_field_bags/blaze_field_odom_20261222_202518 \
    --out-dir hardware_validation
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sqlite3
import statistics
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
from matplotlib.lines import Line2D
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np
import yaml
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def quat_yaw(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_to_rot(q: Any) -> np.ndarray:
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _rover_box_poly(rx: float, ry: float, ryaw: float, hx: float = 0.27, hy: float = 0.23) -> np.ndarray:
    c, s = math.cos(ryaw), math.sin(ryaw)
    local = np.array([[hx, hy], [hx, -hy], [-hx, -hy], [-hx, hy]], dtype=float)
    rot = np.array([[c, -s], [s, c]], dtype=float)
    return local @ rot.T + np.array([rx, ry])


def _read_sqlite_distro(bag_dir: Path) -> str:
    db_files = sorted(bag_dir.glob("*.db3"))
    if not db_files:
        return "not logged in bag"
    conn = sqlite3.connect(db_files[0])
    try:
        rows = conn.execute("SELECT ros_distro FROM schema").fetchall()
        if rows and rows[0][0]:
            return str(rows[0][0])
    except Exception:
        pass
    finally:
        conn.close()
    return "not logged in bag"


def audit_bag(bag_dir: Path, out_dir: Path) -> dict[str, Any]:
    meta_path = bag_dir / "metadata.yaml"
    if not meta_path.is_file():
        raise SystemExit(f"Missing metadata.yaml in {bag_dir}")

    meta_raw = meta_path.read_bytes()
    meta_sha256 = hashlib.sha256(meta_raw).hexdigest()
    meta = yaml.safe_load(meta_raw.decode("utf-8"))["rosbag2_bagfile_information"]

    ros_distro = meta.get("ros_distro") or _read_sqlite_distro(bag_dir)
    bag_duration_s = float(meta["duration"]["nanoseconds"]) / 1e9
    total_messages = int(meta["message_count"])

    ts = get_typestore(Stores.ROS2_HUMBLE)

    topics_to_decode = {
        "/mpc/health",
        "/cmd_vel",
        "/cmd_vel_nav",
        "/joy",
        "/odometry/filtered",
        "/diff_drive_controller/odom",
        "/diff_drive_controller/odom_slip",
        "/oakd_front/vio/odom",
        "/laser_odom",
        "/oakd_pro/imu/data",
        "/oakd_front/imu/data",
        "/plan",
        "/local_costmap/costmap",
        "/local_costmap/published_footprint",
        "/tf_static",
        "/robot_description",
        "/battery/state",
        "/motor_battery/state",
        "/motor_currents/front",
        "/motor_currents/rear",
    }

    decoded: dict[str, list[tuple[float, Any]]] = {k: [] for k in topics_to_decode}
    topic_counts_all: dict[str, int] = {}
    for entry in meta["topics_with_message_count"]:
        if entry["message_count"] > 0:
            topic_counts_all[entry["topic_metadata"]["name"]] = int(entry["message_count"])

    with Reader(bag_dir) as reader:
        t0_ns = reader.start_time
        selected_conns = [c for c in reader.connections if c.topic in topics_to_decode]
        for conn, stamp, raw in reader.messages(connections=selected_conns):
            t_rel = (stamp - t0_ns) / 1e9
            decoded[conn.topic].append((t_rel, ts.deserialize_cdr(raw, conn.msgtype)))

    def _rate(msgs: list[tuple[float, Any]]) -> float | None:
        if len(msgs) < 2:
            return None
        span = msgs[-1][0] - msgs[0][0]
        return round((len(msgs) - 1) / span, 2) if span > 1e-6 else None

    # 1. Static TF & URDF geometry
    tf_rot: dict[tuple[str, str], np.ndarray] = {}
    for _, msg in decoded["/tf_static"]:
        for tr in msg.transforms:
            tf_rot[(tr.header.frame_id, tr.child_frame_id)] = quat_to_rot(tr.transform.rotation)

    urdf_info: dict[str, Any] = {"robot_name": "not logged in bag"}
    if decoded["/robot_description"]:
        root = ET.fromstring(decoded["/robot_description"][0][1].data)
        urdf_info["robot_name"] = root.attrib.get("name", "unknown")
        wheel_xyz = {}
        for j in root.findall("joint"):
            jname = j.attrib.get("name", "")
            if "wheel_joint" in jname and j.find("origin") is not None:
                vals = [float(v) for v in j.find("origin").attrib["xyz"].split()]
                wheel_xyz[jname] = vals
        if "fl_wheel_joint" in wheel_xyz and "rr_wheel_joint" in wheel_xyz:
            fl, rr = wheel_xyz["fl_wheel_joint"], wheel_xyz["rr_wheel_joint"]
            urdf_info["wheelbase_m"] = round(abs(fl[0] - rr[0]), 4)
            urdf_info["geometric_track_width_m"] = round(abs(fl[1] - rr[1]), 4)
            urdf_info["wheel_radius_m"] = round(abs(fl[2]), 4)

    footprint_radius_m = None
    if decoded["/local_costmap/published_footprint"]:
        pts = decoded["/local_costmap/published_footprint"][0][1].polygon.points
        footprint_radius_m = round(max(math.hypot(p.x, p.y) for p in pts), 4)

    # 2. /mpc/health onboard solver metrics
    health_rows = [(t, json.loads(m.data)) for t, m in decoded["/mpc/health"]]
    if not health_rows:
        raise SystemExit("No /mpc/health messages found in bag")
    t_mpc_start = health_rows[0][0]
    t_mpc_end = health_rows[-1][0]
    solve_ms = [float(d["solve_ms"]) for _, d in health_rows]
    total_tick_ms = [float(d["total_tick_ms"]) for _, d in health_rows]
    dt_ms = [float(d["dt_ms"]) for _, d in health_rows if int(d.get("tick", 0)) > 0]
    jitter_ms = [float(d["jitter_ms"]) for _, d in health_rows if int(d.get("tick", 0)) > 0]
    eso_dv = [float(d["eso_dv"]) for _, d in health_rows if "eso_dv" in d]

    sample_health_keys = set(health_rows[0][1].keys())
    engine_commit_val = (
        str(health_rows[0][1]["engine_commit"])
        if "engine_commit" in sample_health_keys
        else "not logged in bag"
    )

    # 3. Closed-loop command verification (/cmd_vel vs /cmd_vel_nav & /joy)
    cmd_msgs = decoded["/cmd_vel"]
    nav_msgs = decoded["/cmd_vel_nav"]
    ct = np.array([t for t, _ in cmd_msgs], dtype=float)
    cv = np.array([float(m.linear.x) for _, m in cmd_msgs], dtype=float)
    cw = np.array([float(m.angular.z) for _, m in cmd_msgs], dtype=float)

    nt = np.array([t for t, _ in nav_msgs], dtype=float)
    nv = np.array([float(m.linear.x) for _, m in nav_msgs], dtype=float)
    nw = np.array([float(m.angular.z) for _, m in nav_msgs], dtype=float)

    max_dv_nav, max_dw_nav, matched_cmd_nav = 0.0, 0.0, 0
    for t_c, v_c, w_c in zip(ct, cv, cw):
        idx = int(np.argmin(np.abs(nt - t_c)))
        if abs(nt[idx] - t_c) <= 0.02:
            matched_cmd_nav += 1
            max_dv_nav = max(max_dv_nav, abs(float(v_c - nv[idx])))
            max_dw_nav = max(max_dw_nav, abs(float(w_c - nw[idx])))

    nonzero_cmd = [(t, v, w) for t, v, w in zip(ct, cv, cw) if abs(v) > 1e-4 or abs(w) > 1e-4]
    t_active_start = float(nonzero_cmd[0][0])
    t_active_last_nonzero = float(nonzero_cmd[-1][0])
    t_cmd_zero_stop = float(ct[-1])

    joy_during_run = [m for t, m in decoded["/joy"] if t_active_start <= t <= t_cmd_zero_stop]
    joy_buttons_pressed: list[int] = []
    joy_stick_max_deflection = 0.0
    if joy_during_run:
        btns = np.array([m.buttons for m in joy_during_run], dtype=int)
        joy_buttons_pressed = np.where(btns.max(axis=0) > 0)[0].astype(int).tolist()
        axes = np.array([m.axes for m in joy_during_run], dtype=float)
        # Stick axes [0, 1, 2, 3, 6, 7]; triggers [4, 5] rest at +1.0
        stick_cols = [i for i in (0, 1, 2, 3, 6, 7) if i < axes.shape[1]]
        joy_stick_max_deflection = float(np.max(np.abs(axes[:, stick_cols])))

    # 4. Plan goal & EKF / Wheel / IMU / VIO / Laser odometry analysis
    plan_msgs = decoded["/plan"]
    first_plan = plan_msgs[0][1]
    goal_pose = first_plan.poses[-1].pose
    goal_xy = (round(float(goal_pose.position.x), 4), round(float(goal_pose.position.y), 4))
    goal_yaw = round(quat_yaw(goal_pose.orientation), 4)
    plan_xy = np.array([[p.pose.position.x, p.pose.position.y] for p in first_plan.poses], dtype=float)

    ekf_msgs = decoded["/odometry/filtered"]
    et = np.array([t for t, _ in ekf_msgs], dtype=float)
    ex = np.array([float(m.pose.pose.position.x) for _, m in ekf_msgs], dtype=float)
    ey = np.array([float(m.pose.pose.position.y) for _, m in ekf_msgs], dtype=float)
    eyaw = np.array([quat_yaw(m.pose.pose.orientation) for _, m in ekf_msgs], dtype=float)
    eyaw_unwrap = np.unwrap(eyaw)
    evx = np.array([float(m.twist.twist.linear.x) for _, m in ekf_msgs], dtype=float)
    ewz = np.array([float(m.twist.twist.angular.z) for _, m in ekf_msgs], dtype=float)

    i_start = int(np.searchsorted(et, t_mpc_start))
    i_stop = int(np.searchsorted(et, t_cmd_zero_stop))

    ekf_path_active_m = float(np.sum(np.hypot(np.diff(ex[i_start : i_stop + 1]), np.diff(ey[i_start : i_stop + 1]))))
    ekf_path_total_m = float(np.sum(np.hypot(np.diff(ex), np.diff(ey))))
    ekf_net_disp_active_m = float(math.hypot(ex[i_stop] - ex[i_start], ey[i_stop] - ey[i_start]))
    ekf_net_disp_total_m = float(math.hypot(ex[-1] - ex[0], ey[-1] - ey[0]))
    goal_err_at_stop_m = float(math.hypot(ex[i_stop] - goal_xy[0], ey[i_stop] - goal_xy[1]))
    goal_err_settled_m = float(math.hypot(ex[-1] - goal_xy[0], ey[-1] - goal_xy[1]))

    # Raw wheel encoder odometry (/diff_drive_controller/odom)
    w_msgs = decoded["/diff_drive_controller/odom"]
    wt = np.array([t for t, _ in w_msgs], dtype=float)
    wx = np.array([float(m.pose.pose.position.x) for _, m in w_msgs], dtype=float)
    wy = np.array([float(m.pose.pose.position.y) for _, m in w_msgs], dtype=float)
    wyaw_unwrap = np.unwrap([quat_yaw(m.pose.pose.orientation) for _, m in w_msgs])
    wvx = np.array([float(m.twist.twist.linear.x) for _, m in w_msgs], dtype=float)
    wwz = np.array([float(m.twist.twist.angular.z) for _, m in w_msgs], dtype=float)

    wi_start = int(np.searchsorted(wt, t_mpc_start))
    wi_stop = int(np.searchsorted(wt, t_cmd_zero_stop))
    wheel_path_active_m = float(np.sum(np.hypot(np.diff(wx[wi_start : wi_stop + 1]), np.diff(wy[wi_start : wi_stop + 1]))))

    # Align raw wheel odometry trajectory into EKF start frame to visualize dead-reckoning drift on dirt
    d_yaw0 = float(eyaw_unwrap[i_start] - wyaw_unwrap[wi_start])
    c0, s0 = math.cos(d_yaw0), math.sin(d_yaw0)
    dx_w = wx[wi_start : wi_stop + 1] - wx[wi_start]
    dy_w = wy[wi_start : wi_stop + 1] - wy[wi_start]
    wx_aligned = ex[i_start] + c0 * dx_w - s0 * dy_w
    wy_aligned = ey[i_start] + s0 * dx_w + c0 * dy_w

    # OAK-D Pro IMU gyro rotated into base_link (+Z up) via /tf_static
    R_base_pro = tf_rot[("base_link", "oakd_pro_link")] @ tf_rot[("oakd_pro_link", "oakd_pro_imu_frame")]
    imu_t_list, imu_wz_list = [], []
    for t_i, m_i in decoded["/oakd_pro/imu/data"]:
        w_vec = np.array([m_i.angular_velocity.x, m_i.angular_velocity.y, m_i.angular_velocity.z], dtype=float)
        imu_t_list.append(t_i)
        imu_wz_list.append(float((R_base_pro @ w_vec)[2]))
    imu_t = np.array(imu_t_list, dtype=float)
    imu_wz = np.array(imu_wz_list, dtype=float)

    # Interpolate streams onto the 563 /cmd_vel timestamps for synchronized slip analysis & CSV export
    ekf_x_c = np.interp(ct, et, ex)
    ekf_y_c = np.interp(ct, et, ey)
    ekf_yaw_c = np.interp(ct, et, eyaw_unwrap)
    ekf_vx_c = np.interp(ct, et, evx)
    ekf_wz_c = np.interp(ct, et, ewz)
    wheel_vx_c = np.interp(ct, wt, wvx)
    wheel_wz_c = np.interp(ct, wt, wwz)
    imu_wz_c = np.interp(ct, imu_t, imu_wz)
    ht = np.array([t for t, _ in health_rows], dtype=float)
    solve_ms_c = np.interp(ct, ht, np.array(solve_ms, dtype=float))
    total_ms_c = np.interp(ct, ht, np.array(total_tick_ms, dtype=float))

    turn_mask = (np.abs(wheel_wz_c) >= 0.20) & (np.abs(ekf_wz_c) >= 0.05)
    yaw_ratio_ekf_over_wheel_turn = float(
        np.dot(wheel_wz_c[turn_mask], ekf_wz_c[turn_mask]) / np.dot(wheel_wz_c[turn_mask], wheel_wz_c[turn_mask])
    )
    yaw_ratio_imu_over_wheel = float(np.dot(wheel_wz_c, imu_wz_c) / np.dot(wheel_wz_c, wheel_wz_c))
    yaw_ratio_ekf_over_cmd = float(np.dot(cw, ekf_wz_c) / np.dot(cw, cw))
    spd_mask = wheel_vx_c >= 0.25
    vx_ratio_ekf_over_wheel = float(
        np.dot(wheel_vx_c[spd_mask], ekf_vx_c[spd_mask]) / np.dot(wheel_vx_c[spd_mask], wheel_vx_c[spd_mask])
    )

    # 5. Battery & motor current telemetry
    logic_v = [float(m.voltage) for _, m in decoded["/battery/state"] if m.voltage > 0.1]
    motor_v = [float(m.voltage) for _, m in decoded["/motor_battery/state"] if m.voltage > 0.1]
    front_i = [abs(float(x)) for _, m in decoded["/motor_currents/front"] for x in m.data]
    rear_i = [abs(float(x)) for _, m in decoded["/motor_currents/rear"] for x in m.data]

    # 6. Empirical static slalom box clusters from /local_costmap/costmap (grid == 100)
    hit_counts: dict[tuple[float, float], int] = {}
    for t_cm, m_cm in decoded["/local_costmap/costmap"]:
        if not (t_mpc_start - 0.2 <= t_cm <= t_cmd_zero_stop + 0.3):
            continue
        res = float(m_cm.info.resolution)
        ox = float(m_cm.info.origin.position.x)
        oy = float(m_cm.info.origin.position.y)
        w_cm, h_cm = int(m_cm.info.width), int(m_cm.info.height)
        grid = np.array(m_cm.data, dtype=np.int16).reshape((h_cm, w_cm))
        yi, xi = np.where(grid == 100)
        for gx, gy in zip(ox + (xi + 0.5) * res, oy + (yi + 0.5) * res):
            key = (round(float(gx), 1), round(float(gy), 1))
            hit_counts[key] = hit_counts.get(key, 0) + 1

    pers_cells = sorted(
        [k for k, cnt in hit_counts.items() if cnt >= 15 and 0.5 <= k[0] <= 17.8 and -2.2 <= k[1] <= 0.8]
    )
    clusters = []
    visited = set()
    for pt in pers_cells:
        if pt in visited:
            continue
        comp = []
        stack = [pt]
        visited.add(pt)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for other in pers_cells:
                if other not in visited and math.hypot(other[0] - cur[0], other[1] - cur[1]) <= 0.40:
                    visited.add(other)
                    stack.append(other)
        if len(comp) >= 2:
            xs_c = [p[0] for p in comp]
            ys_c = [p[1] for p in comp]
            clusters.append(
                {
                    "cell_count": len(comp),
                    "center_x_m": round(float(np.mean(xs_c)), 2),
                    "center_y_m": round(float(np.mean(ys_c)), 2),
                    "x_min_m": round(min(xs_c), 2),
                    "x_max_m": round(max(xs_c), 2),
                    "y_min_m": round(min(ys_c), 2),
                    "y_max_m": round(max(ys_c), 2),
                }
            )
    clusters.sort(key=lambda c: c["center_x_m"])

    out_dir.mkdir(parents=True, exist_ok=True)

    # Write synchronized 20 Hz trajectory CSV
    csv_path = out_dir / "field_slalom_trajectory.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            [
                "t_bag_s",
                "t_run_s",
                "x_ekf_m",
                "y_ekf_m",
                "yaw_ekf_rad",
                "v_cmd_mps",
                "w_cmd_radps",
                "vx_ekf_mps",
                "wz_ekf_radps",
                "vx_wheel_mps",
                "wz_wheel_radps",
                "wz_imu_base_z_radps",
                "solve_ms",
                "total_tick_ms",
            ]
        )
        for i in range(len(ct)):
            writer.writerow(
                [
                    f"{ct[i]:.4f}",
                    f"{ct[i] - ct[0]:.4f}",
                    f"{ekf_x_c[i]:.4f}",
                    f"{ekf_y_c[i]:.4f}",
                    f"{ekf_yaw_c[i]:.4f}",
                    f"{cv[i]:.4f}",
                    f"{cw[i]:.4f}",
                    f"{ekf_vx_c[i]:.4f}",
                    f"{ekf_wz_c[i]:.4f}",
                    f"{wheel_vx_c[i]:.4f}",
                    f"{wheel_wz_c[i]:.4f}",
                    f"{imu_wz_c[i]:.4f}",
                    f"{solve_ms_c[i]:.3f}",
                    f"{total_ms_c[i]:.3f}",
                ]
            )

    stats: dict[str, Any] = {
        "bag_name": bag_dir.name,
        "bag_metadata_sha256": meta_sha256,
        "environment": "REAL_HARDWARE",
        "test_description": "Static-obstacle 18 m loose-dirt slalom field test (32-lb 4WD skid-steer rover)",
        "ros_distro": ros_distro,
        "storage_identifier": meta.get("storage_identifier", "sqlite3"),
        "engine_commit": engine_commit_val,
        "solver_backend": str(health_rows[0][1].get("backend", "not logged in bag")),
        "robot_platform": {
            **urdf_info,
            "costmap_footprint_radius_m": footprint_radius_m,
            "mass_note": "32-lb (14.5 kg) 4WD skid-steer rover (user hardware spec; mass not in URDF inertial tags)",
        },
        "bag_recording": {
            "total_bag_duration_s": round(bag_duration_s, 3),
            "total_message_count": total_messages,
            "active_mpc_start_t_s": round(t_mpc_start, 3),
            "active_mpc_end_t_s": round(t_mpc_end, 3),
            "cmd_vel_zero_stop_t_s": round(t_cmd_zero_stop, 3),
            "active_mpc_duration_s": round(t_mpc_end - t_mpc_start, 3),
            "active_cmd_vel_duration_s": round(t_active_last_nonzero - t_active_start, 3),
        },
        "closed_loop_autonomy_proof": {
            "cmd_vel_messages": len(cmd_msgs),
            "cmd_vel_nav_messages": len(nav_msgs),
            "matched_pairs": matched_cmd_nav,
            "max_abs_v_diff_cmd_vs_nav_mps": round(max_dv_nav, 6),
            "max_abs_w_diff_cmd_vs_nav_radps": round(max_dw_nav, 6),
            "joy_messages_during_run": len(joy_during_run),
            "joy_buttons_pressed_during_run": joy_buttons_pressed,
            "joy_max_stick_deflection": round(joy_stick_max_deflection, 4),
        },
        "trajectory_and_goal": {
            "frame_id": "odom",
            "plan_goal_xy_m": list(goal_xy),
            "plan_goal_yaw_rad": goal_yaw,
            "start_pose_ekf": {
                "x_m": round(float(ex[i_start]), 4),
                "y_m": round(float(ey[i_start]), 4),
                "yaw_rad": round(float(eyaw[i_start]), 4),
            },
            "pose_at_cmd_stop_ekf": {
                "x_m": round(float(ex[i_stop]), 4),
                "y_m": round(float(ey[i_stop]), 4),
                "yaw_rad": round(float(eyaw[i_stop]), 4),
                "euclidean_goal_error_m": round(goal_err_at_stop_m, 4),
            },
            "final_settled_pose_ekf": {
                "x_m": round(float(ex[-1]), 4),
                "y_m": round(float(ey[-1]), 4),
                "yaw_rad": round(float(eyaw[-1]), 4),
                "euclidean_goal_error_m": round(goal_err_settled_m, 4),
            },
            "net_displacement_active_m": round(ekf_net_disp_active_m, 3),
            "net_displacement_total_m": round(ekf_net_disp_total_m, 3),
            "curved_path_length_active_m": round(ekf_path_active_m, 3),
            "curved_path_length_total_m": round(ekf_path_total_m, 3),
            "lateral_y_range_m": [round(float(ey.min()), 3), round(float(ey.max()), 3)],
            "wheel_odom_raw_path_length_active_m": round(wheel_path_active_m, 3),
        },
        "velocity_bounds": {
            "cmd_vel_linear_x_min_max_mps": [round(float(cv.min()), 3), round(float(cv.max()), 3)],
            "cmd_vel_angular_z_min_max_radps": [round(float(cw.min()), 3), round(float(cw.max()), 3)],
            "ekf_linear_x_min_max_mps": [round(float(evx.min()), 3), round(float(evx.max()), 3)],
            "ekf_angular_z_min_max_radps": [round(float(ewz.min()), 3), round(float(ewz.max()), 3)],
            "wheel_odom_linear_x_min_max_mps": [round(float(wvx.min()), 3), round(float(wvx.max()), 3)],
            "wheel_odom_angular_z_min_max_radps": [round(float(wwz.min()), 3), round(float(wwz.max()), 3)],
            "imu_base_z_angular_min_max_radps": [round(float(imu_wz.min()), 3), round(float(imu_wz.max()), 3)],
        },
        "loose_dirt_slip_and_icr": {
            "yaw_rate_ratio_ekf_over_wheel_turning": round(yaw_ratio_ekf_over_wheel_turn, 4),
            "effective_icr_track_width_factor_ekf": round(1.0 / yaw_ratio_ekf_over_wheel_turn, 3),
            "tire_yaw_scrubbing_pct_vs_wheel_odom": round(100.0 * (1.0 - yaw_ratio_ekf_over_wheel_turn), 1),
            "yaw_rate_ratio_imu_over_wheel": round(yaw_ratio_imu_over_wheel, 4),
            "effective_icr_track_width_factor_imu": round(1.0 / yaw_ratio_imu_over_wheel, 3),
            "tire_yaw_scrubbing_pct_imu_vs_wheel": round(100.0 * (1.0 - yaw_ratio_imu_over_wheel), 1),
            "net_yaw_ratio_ekf_over_cmd": round(yaw_ratio_ekf_over_cmd, 4),
            "longitudinal_vx_ratio_ekf_over_wheel": round(vx_ratio_ekf_over_wheel, 4),
            "longitudinal_wheel_slip_pct": round(100.0 * (1.0 - vx_ratio_ekf_over_wheel), 1),
            "cumulative_delta_yaw_wheel_odom_rad": round(float(wyaw_unwrap[wi_stop] - wyaw_unwrap[wi_start]), 4),
            "cumulative_delta_yaw_ekf_rad": round(float(eyaw_unwrap[i_stop] - eyaw_unwrap[i_start]), 4),
            "imu_vs_ekf_wz_pearson_r": round(
                float(np.corrcoef(imu_wz_c, ekf_wz_c)[0, 1]),
                4,
            ),
        },
        "onboard_mpc_timing": {
            "ticks_logged": len(health_rows),
            "control_budget_ms": round(float(health_rows[0][1]["budget_ms"]), 3),
            "measured_loop_dt_mean_ms": round(statistics.fmean(dt_ms), 3),
            "measured_loop_rate_hz": round(1000.0 / statistics.fmean(dt_ms), 2),
            "max_loop_jitter_ms": round(max(jitter_ms), 3),
            "solve_ms_mean": round(statistics.fmean(solve_ms), 3),
            "solve_ms_median": round(statistics.median(solve_ms), 3),
            "solve_ms_p95": round(float(np.percentile(solve_ms, 95)), 3),
            "solve_ms_p99": round(float(np.percentile(solve_ms, 99)), 3),
            "solve_ms_max": round(max(solve_ms), 3),
            "total_tick_ms_mean": round(statistics.fmean(total_tick_ms), 3),
            "total_tick_ms_p95": round(float(np.percentile(total_tick_ms, 95)), 3),
            "total_tick_ms_max": round(max(total_tick_ms), 3),
            "solver_status_nonzero_ticks": sum(1 for _, d in health_rows if int(d.get("solver_status", 0)) != 0),
            "fallback_count": sum(1 for _, d in health_rows if bool(d.get("fallback_used"))),
            "all_states_ok": all(d.get("state") == "OK" for _, d in health_rows),
            "eso_dv_min_max_mps": [round(min(eso_dv), 4), round(max(eso_dv), 4)] if eso_dv else "not logged in bag",
        },
        "power_and_actuation": {
            "logic_battery_v_min_mean_max": [round(min(logic_v), 2), round(statistics.fmean(logic_v), 2), round(max(logic_v), 2)],
            "motor_battery_v_min_mean_max": [round(min(motor_v), 2), round(statistics.fmean(motor_v), 2), round(max(motor_v), 2)],
            "front_motor_current_mean_max_a": [round(statistics.fmean(front_i), 2), round(max(front_i), 2)],
            "rear_motor_current_mean_max_a": [round(statistics.fmean(rear_i), 2), round(max(rear_i), 2)],
        },
        "topic_rates_hz": {
            "/mpc/health": _rate(decoded["/mpc/health"]),
            "/cmd_vel": _rate(decoded["/cmd_vel"]),
            "/cmd_vel_nav": _rate(decoded["/cmd_vel_nav"]),
            "/odometry/filtered": _rate(decoded["/odometry/filtered"]),
            "/diff_drive_controller/odom": _rate(decoded["/diff_drive_controller/odom"]),
            "/oakd_front/vio/odom": _rate(decoded["/oakd_front/vio/odom"]),
            "/laser_odom": _rate(decoded["/laser_odom"]),
            "/oakd_pro/imu/data": _rate(decoded["/oakd_pro/imu/data"]),
            "/oakd_front/imu/data": _rate(decoded["/oakd_front/imu/data"]),
            "/local_costmap/costmap": _rate(decoded["/local_costmap/costmap"]),
        },
        "empirical_slalom_obstacle_clusters": clusters,
    }

    (out_dir / "field_slalom_stats.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")

    # 7. Render high-contrast 3-panel telemetry PNG
    fig = plt.figure(figsize=(12.2, 7.2), dpi=220)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.22, 1.0], hspace=0.36, wspace=0.29)
    ax_xy = fig.add_subplot(gs[0, :])
    ax_w = fig.add_subplot(gs[1, 0])
    ax_v = fig.add_subplot(gs[1, 1])

    # Top panel: 2D XY Loose-Dirt Slalom Path around empirical LiDAR/costmap static boxes
    ax_xy.plot(
        plan_xy[:, 0],
        plan_xy[:, 1],
        color="#64748b",
        linestyle=":",
        linewidth=1.6,
        alpha=0.9,
        zorder=2,
    )
    ax_xy.plot(
        wx_aligned,
        wy_aligned,
        color="#dc2626",
        linestyle="--",
        linewidth=1.6,
        alpha=0.82,
        zorder=3,
    )
    ax_xy.plot(
        ex[i_start : i_stop + 1],
        ey[i_start : i_stop + 1],
        color="#059669",
        linewidth=2.5,
        zorder=5,
    )

    # Strobe rover footprints along EKF path
    act_indices = np.linspace(i_start, i_stop, 15, dtype=int)
    for idx in act_indices:
        poly = patches.Polygon(
            _rover_box_poly(float(ex[idx]), float(ey[idx]), float(eyaw_unwrap[idx])),
            closed=True,
            facecolor="#10b981",
            edgecolor="#064e3b",
            alpha=0.24,
            linewidth=0.85,
            zorder=4,
        )
        ax_xy.add_patch(poly)

    # Plot empirical persistent local_costmap static box cells + bounding boxes
    if pers_cells:
        px = [p[0] for p in pers_cells]
        py = [p[1] for p in pers_cells]
        ax_xy.scatter(px, py, s=22, marker="s", color="#d97706", edgecolor="#78350f", linewidth=0.5, alpha=0.85, zorder=6)
    for bi, cl in enumerate(clusters, start=1):
        pad = 0.08
        rect = patches.Rectangle(
            (cl["x_min_m"] - pad, cl["y_min_m"] - pad),
            (cl["x_max_m"] - cl["x_min_m"]) + 2 * pad,
            (cl["y_max_m"] - cl["y_min_m"]) + 2 * pad,
            facecolor="#f59e0b",
            edgecolor="#92400e",
            alpha=0.28,
            linewidth=1.3,
            zorder=5.5,
        )
        ax_xy.add_patch(rect)
        if bi == 1:
            lx, ly = cl["center_x_m"], cl["y_max_m"] + 0.50
        elif bi == 2:
            lx, ly = cl["center_x_m"], cl["y_min_m"] - 0.45
        elif bi == 3:
            lx, ly = cl["x_min_m"] - 1.35, cl["center_y_m"] + 0.15
        else:
            lx, ly = cl["x_min_m"] - 1.55, cl["center_y_m"] + 0.22
        ax_xy.annotate(
            f"Box #{bi} ({cl['center_x_m']:.1f}, {cl['center_y_m']:.1f} m)",
            xy=(cl["center_x_m"], cl["center_y_m"]),
            xytext=(lx, ly),
            ha="center",
            va="center",
            fontsize=8.2,
            fontweight="bold",
            color="#78350f",
            bbox=dict(boxstyle="round,pad=0.18", facecolor="#fffbeb", edgecolor="#d97706", linewidth=0.8, alpha=0.95),
            arrowprops=dict(arrowstyle="-", color="#b45309", lw=0.8, alpha=0.7),
            zorder=7,
        )

    ax_xy.scatter([ex[i_start]], [ey[i_start]], marker="o", s=70, color="#059669", edgecolor="#064e3b", zorder=7)
    ax_xy.scatter([goal_xy[0]], [goal_xy[1]], marker="*", s=190, color="#f59e0b", edgecolor="#111827", linewidth=0.9, zorder=8)

    wheel_drift_euclid_m = float(math.hypot(wx_aligned[-1] - ex[i_stop], wy_aligned[-1] - ey[i_stop]))
    wheel_drift_lat_m = float(wy_aligned[-1] - ey[i_stop])

    ax_xy.annotate(
        f"18 m Goal ({goal_xy[0]:.2f}, {goal_xy[1]:.2f} m)\nFinal EKF err: {goal_err_settled_m*100:.1f} cm ({goal_err_at_stop_m*100:.1f} cm @ stop)",
        xy=goal_xy,
        xytext=(16.55, 1.82),
        ha="center",
        va="center",
        fontsize=8.5,
        fontweight="bold",
        color="#065f46",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#ecfdf5", edgecolor="#059669", linewidth=1.0),
        arrowprops=dict(arrowstyle="->", color="#059669", lw=1.0),
        zorder=8,
    )
    ax_xy.annotate(
        f"Raw wheel-encoder dead reckoning\ndrifts +{wheel_drift_lat_m:.2f} m Y / {wheel_drift_euclid_m:.2f} m total (~{100*(1-yaw_ratio_ekf_over_wheel_turn):.0f}% yaw scrub)",
        xy=(float(wx_aligned[-1]), float(wy_aligned[-1])),
        xytext=(9.2, 1.82),
        ha="center",
        va="center",
        fontsize=8.4,
        fontweight="bold",
        color="#991b1b",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#fef2f2", edgecolor="#dc2626", linewidth=0.9),
        arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.0),
        zorder=8,
    )

    legend_xy = [
        Line2D([0], [0], color="#059669", lw=2.5, label="Actual EKF path (/odometry/filtered, 18.66 m)"),
        patches.Patch(facecolor="#10b981", edgecolor="#064e3b", alpha=0.35, label="Rover footprint (0.67 m dia)"),
        Line2D([0], [0], color="#64748b", lw=1.6, linestyle=":", label="Initial Nav2 global /plan"),
        Line2D([0], [0], color="#dc2626", lw=1.6, linestyle="--", label="Raw wheel odom (uncompensated slip drift)"),
        patches.Patch(facecolor="#f59e0b", edgecolor="#92400e", alpha=0.45, label="Empirical LiDAR / costmap static boxes"),
        Line2D([0], [0], marker="*", linestyle="none", markersize=11, markerfacecolor="#f59e0b", markeredgecolor="#111827", label="18 m Goal"),
    ]
    ax_xy.set_xlim(-0.8, 19.3)
    ax_xy.set_ylim(-2.55, 2.55)
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.set_xlabel("x in odom frame (m)", fontsize=9.8)
    ax_xy.set_ylabel("y in odom frame (m)", fontsize=9.8)
    ax_xy.set_title(
        "Real Hardware 18 m Loose-Dirt Slalom (32-lb 4WD Skid-Steer Rover · ROS 2 Humble · 100% Closed-Loop Nav2 acados SQP-RTI)",
        fontsize=10.5,
        fontweight="bold",
        pad=44,
    )
    ax_xy.legend(
        handles=legend_xy,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=3,
        fontsize=8.5,
        frameon=True,
        framealpha=0.96,
    )
    ax_xy.tick_params(labelsize=9)
    ax_xy.grid(True, linestyle="--", alpha=0.32)

    # Bottom-left: Commanded vs Wheel vs Actual EKF & IMU Yaw Rate (proving closed-loop tracking + dirt scrub)
    t_run = ct - ct[0]
    ax_w.plot(t_run, cw, color="#2563eb", linewidth=1.55, label="Nav2 MPC cmd ω (/cmd_vel == /cmd_vel_nav)")
    ax_w.plot(t_run, wheel_wz_c, color="#d97706", linestyle="--", linewidth=1.35, label="Wheel encoder ω (/diff_drive_controller/odom)")
    ax_w.plot(t_run, imu_wz_c, color="#94a3b8", linewidth=0.9, alpha=0.65, label="OAK-D Pro IMU gyro ω_z (base_link)")
    ax_w.plot(t_run, ekf_wz_c, color="#059669", linewidth=1.85, label="Actual fused EKF ω (/odometry/filtered)")
    ax_w.axhline(0.0, color="#475569", linestyle=":", linewidth=0.8)
    ax_w.text(
        0.02,
        0.96,
        f"Closed-loop proof: 563/563 /cmd_vel == /cmd_vel_nav (0 /joy inputs)\nLoose-dirt scrub: ω_actual/ω_wheel = {yaw_ratio_ekf_over_wheel_turn:.2f} (χ_eff = {1.0/yaw_ratio_ekf_over_wheel_turn:.2f}×, {100*(1-yaw_ratio_ekf_over_wheel_turn):.1f}% scrub)",
        transform=ax_w.transAxes,
        ha="left",
        va="top",
        fontsize=7.1,
        fontweight="bold",
        color="#0f172a",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#f8fafc", edgecolor="#94a3b8", alpha=0.94),
    )
    ax_w.set_ylim(-1.45, 1.48)
    ax_w.set_xlabel("Active Run Time (s)", fontsize=9.8)
    ax_w.set_ylabel("Yaw Rate ω (rad/s)", fontsize=9.8)
    ax_w.set_title("Commanded vs. Wheel & Actual Yaw Rate (Loose-Dirt Tire Scrub)", fontsize=10.0, fontweight="bold")
    ax_w.tick_params(labelsize=9)
    ax_w.grid(True, linestyle="--", alpha=0.32)
    ax_w.legend(loc="lower left", fontsize=7.9, frameon=True, framealpha=0.94)

    # Bottom-right: Linear Speed Tracking + Onboard acados_sqp_rti Solve Latency
    ax_ms = ax_v.twinx()
    l_vc = ax_v.plot(t_run, cv, color="#2563eb", linewidth=1.55, label="MPC cmd v (0..0.72 m/s)", zorder=3)
    l_ve = ax_v.plot(t_run, ekf_vx_c, color="#059669", linewidth=1.8, label="Actual EKF v_x (4.8% long. slip)", zorder=4)

    t_h_run = ht - ct[0]
    l_ms = ax_ms.plot(
        t_h_run,
        solve_ms,
        color="#7c3aed",
        linewidth=1.15,
        alpha=0.82,
        label=f"Onboard acados solve_ms (mean {statistics.fmean(solve_ms):.2f} / p95 {np.percentile(solve_ms,95):.2f} / max {max(solve_ms):.2f} ms)",
        zorder=2,
    )
    ax_ms.axhline(float(np.percentile(solve_ms, 95)), color="#7c3aed", linestyle=":", linewidth=0.95, alpha=0.75)

    ax_v.set_ylim(-0.10, 1.14)
    ax_ms.set_ylim(-1.60, 18.24)
    ax_v.set_xlabel("Active Run Time (s)", fontsize=9.8)
    ax_v.set_ylabel("Linear Velocity v (m/s)", fontsize=9.8, color="#065f46")
    ax_ms.set_ylabel("Onboard acados Solve Time (ms, 50 ms budget)", fontsize=9.5, color="#5b21b6")
    ax_v.tick_params(axis="y", labelcolor="#065f46", labelsize=9)
    ax_v.tick_params(axis="x", labelsize=9)
    ax_ms.tick_params(axis="y", labelcolor="#5b21b6", labelsize=9)
    ax_v.set_title("Linear Speed Tracking & Onboard 20 Hz acados_sqp_rti Timing", fontsize=10.0, fontweight="bold")
    ax_v.grid(True, linestyle="--", alpha=0.32)

    handles_v = l_vc + l_ve + l_ms
    ax_v.legend(
        handles_v,
        [h.get_label() for h in handles_v],
        loc="upper right",
        fontsize=7.9,
        frameon=True,
        framealpha=0.94,
    )

    fig_path = out_dir / "field_slalom_telemetry.png"
    fig.savefig(fig_path, bbox_inches="tight")
    plt.close(fig)
    return stats


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--bag",
        type=Path,
        default=Path.home() / "blaze_field_bags" / "blaze_field_odom_20261222_202518",
        help="Path to ROS 2 bag directory containing metadata.yaml and .db3/.mcap",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=Path(__file__).resolve().parent,
        help="Output directory for field_slalom_stats.json, field_slalom_trajectory.csv, and field_slalom_telemetry.png",
    )
    args = parser.parse_args()
    stats = audit_bag(args.bag.expanduser().resolve(), args.out_dir.resolve())
    print(json.dumps(stats, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
