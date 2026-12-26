"""Turn a rosbag2 log into the CSV that POST /v1/sysid/fit accepts.

Ground-robot output columns:

    t,x,y,yaw,vx,vy,wz,u0,u1

Reads ``.db3`` and ``.mcap`` with the pure-Python ``rosbags`` package first
(no ROS 2 install). Falls back to ``rosbag2_py`` when ``rosbags`` is absent.
``/cmd_vel`` may be ``geometry_msgs/msg/Twist`` or ``TwistStamped``.
Optional ``--imu`` replaces ``wz`` with ``sensor_msgs/Imu.angular_velocity.z``.
``resample_cmd_odom`` still emits the legacy twist rows ``t,u0,u1,y0,y1``.

    python3 rosbag_to_sysid_csv.py --bag run --cmd /cmd_vel --odom /odom --dt 0.05 --out drive_log.csv
    python3 rosbag_to_sysid_csv.py --bag run.mcap --imu /imu/data --out drive_log.csv
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


def write_sysid_csv(path: str | Path, header: list[str], rows: list[list[float]]) -> None:
    with Path(path).open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for row in rows:
            writer.writerow(
                [f"{float(value):.12g}" if idx == 0 else f"{float(value):.8g}" for idx, value in enumerate(row)]
            )


def storage_id_for(path: Path) -> str:
    if path.suffix == ".mcap":
        return "mcap"
    if path.is_dir() and any(path.glob("*.mcap")):
        return "mcap"
    return "sqlite3"


def _header_stamp_s(message, fallback_s: float) -> float:
    header = getattr(message, "header", None)
    stamp = getattr(header, "stamp", None) if header is not None else None
    if stamp is None:
        return float(fallback_s)
    seconds = float(getattr(stamp, "sec", 0.0)) + 1.0e-9 * float(getattr(stamp, "nanosec", 0.0))
    if seconds <= 0.0:
        return float(fallback_s)
    return seconds


def _twist_of(message):
    nested = getattr(message, "twist", None)
    if nested is not None and hasattr(nested, "twist"):
        return nested.twist
    if nested is not None and hasattr(nested, "linear") and not hasattr(nested, "twist"):
        return nested
    return message


def command_velocity(message):
    """Velocity from a Twist, or from TwistStamped via ``msg.twist``."""

    stamped = getattr(message, "twist", None)
    if stamped is not None and hasattr(stamped, "linear") and not hasattr(stamped, "twist"):
        return stamped
    return message


def _command_velocity(message):
    return command_velocity(message)


def _zoh_commands(issued: np.ndarray, grid: np.ndarray, timeout_s: float = 0.5) -> np.ndarray:
    times = issued[:, 0]
    idx = np.searchsorted(times, grid, side="right") - 1
    clipped = np.clip(idx, 0, len(times) - 1)
    age = grid - times[clipped]
    valid = (idx >= 0) & (age <= float(timeout_s))
    cols = []
    for index in range(1, issued.shape[1]):
        cols.append(np.where(valid, issued[clipped, index], 0.0))
    return np.column_stack(cols)


def _sorted_pairs(samples: list[tuple[float, float, float]], name: str) -> np.ndarray:
    if len(samples) < 2:
        raise ValueError(f"{name} needs at least two samples")
    rows = np.asarray(samples, dtype=float)
    order = np.argsort(rows[:, 0])
    rows = rows[order]
    keep = np.ones(rows.shape[0], dtype=bool)
    keep[1:] = np.diff(rows[:, 0]) > 1.0e-9
    rows = rows[keep]
    if rows.shape[0] < 2 or not np.all(np.isfinite(rows)):
        raise ValueError(f"{name} timestamps must increase and stay finite")
    return rows


def _interp(samples: np.ndarray, grid: np.ndarray) -> np.ndarray:
    out = np.empty((grid.size, 2), dtype=float)
    out[:, 0] = np.interp(grid, samples[:, 0], samples[:, 1])
    out[:, 1] = np.interp(grid, samples[:, 0], samples[:, 2])
    return out


def resample_cmd_odom(
    commands: list[tuple[float, float, float]],
    odometry: list[tuple[float, float, float]],
    dt: float,
) -> list[tuple[float, float, float, float, float]]:
    """Linearly resample two twist streams onto one uniform grid.

    Each sample is ``(time, linear_x, angular_z)``. The grid starts at the
    later of the two first stamps and stops at the earlier of the two last
    stamps. Rows are ``(t, u0, u1, y0, y1)``.
    """

    if dt <= 0.0 or not np.isfinite(dt):
        raise ValueError("dt must be finite and > 0")
    command = _sorted_pairs(commands, "cmd_vel")
    measured = _sorted_pairs(odometry, "odom")
    start = max(command[0, 0], measured[0, 0])
    stop = min(command[-1, 0], measured[-1, 0])
    if stop + 1.0e-9 < start:
        raise ValueError("cmd_vel and odom do not overlap")
    count = int(np.floor((stop - start) / dt)) + 1
    grid = start + dt * np.arange(count, dtype=float)
    grid = grid[grid <= stop + 1.0e-9]
    if grid.size == 0:
        raise ValueError("dt is longer than the overlap")
    commanded = _interp(command, grid)
    observed = _interp(measured, grid)
    rows = []
    for index, stamp in enumerate(grid):
        rows.append(
            (
                float(stamp),
                float(commanded[index, 0]),
                float(commanded[index, 1]),
                float(observed[index, 0]),
                float(observed[index, 1]),
            )
        )
    return rows


def resample_ground(
    odom: list[tuple],
    commands: list[tuple],
    dt: float,
    *,
    imu_samples: list[tuple] | None = None,
) -> tuple[list[str], list[list[float]]]:
    if dt <= 0.0 or not np.isfinite(dt):
        raise ValueError("dt must be finite and > 0")
    measured = np.asarray(sorted(odom), dtype=float)
    issued = np.asarray(sorted(commands), dtype=float)
    if measured.shape[0] < 2 or issued.shape[0] < 2:
        raise ValueError("odom and cmd_vel each need at least two samples")
    start = max(float(measured[0, 0]), float(issued[0, 0]))
    stop = min(float(measured[-1, 0]), float(issued[-1, 0]))
    imu_arr = None
    if imu_samples:
        imu_arr = np.asarray(sorted(imu_samples), dtype=float)
        if imu_arr.shape[0] < 2:
            raise ValueError("imu topic needs at least two samples")
        start = max(start, float(imu_arr[0, 0]))
        stop = min(stop, float(imu_arr[-1, 0]))
    if stop + 1.0e-9 < start:
        raise ValueError("cmd_vel, odom, and imu streams do not overlap")
    count = int(np.floor((stop - start) / dt)) + 1
    grid = start + dt * np.arange(count, dtype=float)
    grid = grid[grid <= stop + 1.0e-9]
    if grid.size == 0:
        raise ValueError("dt is longer than the overlap")

    def column(samples: np.ndarray, index: int) -> np.ndarray:
        return np.interp(grid, samples[:, 0], samples[:, index])

    def angle_column(samples: np.ndarray, index: int) -> np.ndarray:
        unwrapped = np.unwrap(samples[:, index])
        interp = np.interp(grid, samples[:, 0], unwrapped)
        return np.arctan2(np.sin(interp), np.cos(interp))

    held = _zoh_commands(issued, grid)
    header = ["t", "x", "y", "yaw", "vx", "vy", "wz", "u0", "u1"]
    wz_series = column(imu_arr, 1) if imu_arr is not None else column(measured, 6)
    yaw_series = angle_column(measured, 3)
    rows = []
    for index, stamp in enumerate(grid):
        rows.append(
            [
                float(stamp - start),
                float(column(measured, 1)[index]),
                float(column(measured, 2)[index]),
                float(yaw_series[index]),
                float(column(measured, 4)[index]),
                float(column(measured, 5)[index]),
                float(wz_series[index]),
                float(held[index, 0]),
                float(held[index, 1]),
            ]
        )
    return header, rows


def _append_odom(odom: list[tuple], message, stamp_s: float) -> None:
    pose = message.pose.pose
    twist = message.twist.twist
    yaw = yaw_from_quaternion(
        float(pose.orientation.x),
        float(pose.orientation.y),
        float(pose.orientation.z),
        float(pose.orientation.w),
    )
    odom.append(
        (
            _header_stamp_s(message, stamp_s),
            float(pose.position.x),
            float(pose.position.y),
            yaw,
            float(twist.linear.x),
            float(twist.linear.y),
            float(twist.angular.z),
        )
    )


def read_with_rosbags(bag: str, cmd_topic: str, odom_topic: str, imu_topic: str = ""):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import Stores, get_typestore

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    path = Path(bag)
    odom: list[tuple] = []
    commands: list[tuple] = []
    imu_samples: list[tuple] = []
    topics = {cmd_topic, odom_topic} | ({imu_topic} if imu_topic else set())
    with Reader(path) as reader:
        connections = [conn for conn in reader.connections if conn.topic in topics]
        present = {conn.topic for conn in connections}
        missing = [name for name in topics if name not in present]
        if missing:
            raise ValueError("bag is missing " + ", ".join(sorted(missing)))
        for conn, timestamp, raw in reader.messages(connections=connections):
            message = typestore.deserialize_cdr(raw, conn.msgtype)
            stamp_s = float(timestamp) * 1.0e-9
            if conn.topic == odom_topic:
                _append_odom(odom, message, stamp_s)
            elif imu_topic and conn.topic == imu_topic:
                imu_samples.append((_header_stamp_s(message, stamp_s), float(message.angular_velocity.z)))
            else:
                twist = _command_velocity(message)
                commands.append((_header_stamp_s(message, stamp_s), float(twist.linear.x), float(twist.angular.z)))
    return odom, commands, imu_samples


def read_with_rosbag2(bag: str, cmd_topic: str, odom_topic: str, imu_topic: str = ""):
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    folder = Path(bag)
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(folder), storage_id=storage_id_for(folder)),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    if imu_topic:
        reader.set_filter(StorageFilter(topics=[cmd_topic, odom_topic, imu_topic]))
    else:
        reader.set_filter(StorageFilter(topics=[cmd_topic, odom_topic]))
    kinds = {item.name: item.type for item in reader.get_all_topics_and_types()}
    missing = [name for name in topics if name not in kinds]
    if missing:
        raise ValueError("bag is missing " + ", ".join(missing))
    odom: list[tuple] = []
    commands: list[tuple] = []
    imu_samples: list[tuple] = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        message = deserialize_message(data, get_message(kinds[topic]))
        stamp_s = float(stamp) * 1.0e-9
        if topic == odom_topic:
            _append_odom(odom, message, stamp_s)
        elif imu_topic and topic == imu_topic:
            imu_samples.append((_header_stamp_s(message, stamp_s), float(message.angular_velocity.z)))
        else:
            twist = _command_velocity(message)
            commands.append((_header_stamp_s(message, stamp_s), float(twist.linear.x), float(twist.angular.z)))
    return odom, commands, imu_samples


def read_twist_streams(bag: str, cmd_topic: str, odom_topic: str):
    """Read commanded and measured twists. Imports rosbag2 only when called."""

    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rosidl_runtime_py.utilities import get_message

    folder = Path(bag)
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(folder), storage_id=storage_id_for(folder)),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    reader.set_filter(StorageFilter(topics=[cmd_topic, odom_topic]))
    kinds = {item.name: item.type for item in reader.get_all_topics_and_types()}
    missing = [name for name in (cmd_topic, odom_topic) if name not in kinds]
    if missing:
        raise ValueError("bag is missing " + ", ".join(missing))
    commands: list[tuple[float, float, float]] = []
    odometry: list[tuple[float, float, float]] = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        message = deserialize_message(data, get_message(kinds[topic]))
        if topic == cmd_topic:
            twist = command_velocity(message)
            commands.append((float(stamp) * 1.0e-9, float(twist.linear.x), float(twist.angular.z)))
        else:
            twist = _twist_of(message)
            odometry.append((float(stamp) * 1.0e-9, float(twist.linear.x), float(twist.angular.z)))
    return commands, odometry


def read_bag_streams(bag: str, cmd_topic: str, odom_topic: str, imu_topic: str = ""):
    try:
        import rosbags  # noqa: F401
    except ImportError:
        return read_with_rosbag2(bag, cmd_topic, odom_topic, imu_topic)
    return read_with_rosbags(bag, cmd_topic, odom_topic, imu_topic)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Resample a rosbag2 log into a /v1/sysid/fit CSV.")
    parser.add_argument("--bag", required=True, help="Bag directory, .db3 file, or .mcap file.")
    parser.add_argument("--cmd", default="/cmd_vel", help="Commanded Twist topic.")
    parser.add_argument("--odom", default="/odom", help="Odometry topic.")
    parser.add_argument("--imu", default="", help="Optional sensor_msgs/Imu topic; wz comes from angular_velocity.z.")
    parser.add_argument("--dt", type=float, default=0.05, help="Output sample period in seconds.")
    parser.add_argument("--out", default="drive_log.csv", help="CSV path to write.")
    args = parser.parse_args(argv)
    try:
        odom, commands, imu_samples = read_bag_streams(args.bag, args.cmd, args.odom, imu_topic=args.imu)
        header, rows = resample_ground(
            odom,
            commands,
            float(args.dt),
            imu_samples=imu_samples if args.imu else None,
        )
        write_sysid_csv(args.out, header, rows)
    except Exception as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(f"wrote {len(rows)} rows to {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
