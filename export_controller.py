"""Download standalone scripts or ROS 2 packages from AutoTuneMPC.

casadi_python and acados_python are free; ros2_node, ros2_package, and
ros2_cpp_package require AUTOTUNE_API_KEY.

Kinematic ICR skid-steer. Lateral velocity is slip times yaw rate.
This is not a dynamic rover model. It ignores dynamic slip.
"""

from __future__ import annotations

import argparse
import base64
import json
import sys
from pathlib import Path

from client import call

TARGETS = ("casadi_python", "acados_python", "ros2_node", "ros2_package", "ros2_cpp_package")


def payload(target: str) -> dict:
    body = {
        "target": target,
        "system": {
            "kind": "nonlinear",
            "name": "icr_skid_steer",
            "parameters": {"dt": 0.1, "slip": 0.2},
            "N": 8,
            "u_min": [0.0, -1.2],
            "u_max": [1.2, 1.2],
            "du_min": [-0.8, -0.8],
            "du_max": [0.8, 0.8],
        },
        "x0": [0.0, 0.0, 0.0],
        "x_ref": [0.4, 0.0, 0.0],
        "Q": [[4.0, 0.0, 0.0], [0.0, 4.0, 0.0], [0.0, 0.0, 4.0]],
        "R": [[0.2, 0.0], [0.0, 0.2]],
        "Rd": [[0.2, 0.0], [0.0, 0.2]],
        "Qf": [[8.0, 0.0, 0.0], [0.0, 8.0, 0.0], [0.0, 0.0, 8.0]],
    }
    if target == "ros2_cpp_package":
        body["nav2_plugin"] = True
    return body


def destination(out: str, filename: str) -> Path:
    path = Path(out)
    if path.exists() and path.is_dir():
        return path / filename
    if out.endswith(("/", "\\")) or path.suffix == "":
        path.mkdir(parents=True, exist_ok=True)
        return path / filename
    path.parent.mkdir(parents=True, exist_ok=True)
    return path


def main() -> None:
    parser = argparse.ArgumentParser(description="Download a standalone script or ROS 2 package.")
    parser.add_argument("--target", choices=TARGETS, default="casadi_python")
    parser.add_argument("--out", default=".", help="Directory or output path for the downloaded file.")
    args = parser.parse_args()
    route = (
        "/v1/export/ros2-package"
        if args.target == "ros2_package"
        else ("/v1/export/ros2-cpp-package" if args.target == "ros2_cpp_package" else "/v1/export")
    )
    needs_key = args.target in ("ros2_node", "ros2_package", "ros2_cpp_package")
    status, raw = call(route, payload(args.target), authenticated=needs_key)
    if status >= 400:
        print(status, file=sys.stderr)
        print(raw, file=sys.stderr)
        raise SystemExit(1)
    body = json.loads(raw)
    default_name = (
        "autotunempc_cpp_controller.zip"
        if args.target == "ros2_cpp_package"
        else ("autotunempc_controller.zip" if args.target == "ros2_package" else "mpc_controller.py")
    )
    filename = str(body.get("filename") or default_name)
    written = destination(args.out, filename)
    if body.get("archive_base64"):
        written.write_bytes(base64.b64decode(body["archive_base64"]))
    else:
        written.write_text(str(body.get("code") or ""), encoding="utf-8")
    print(f"wrote {written}")
    usage = str(body.get("usage") or "").strip()
    if usage:
        print(usage)
    steps = body.get("instructions") or []
    if isinstance(steps, str):
        print(steps)
    else:
        for step in steps:
            print(step)


if __name__ == "__main__":
    main()
