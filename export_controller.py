"""Download standalone scripts, ROS 2 packages, or bare-metal MCU solvers from AutoTuneMPC.

All full codegen export targets spend 1 autotune credit (AUTOTUNE_API_KEY) or
$1.50 Base USDC via x402 v2. Use ``--preview`` to inspect the free export
manifest (file tree, dependencies, and ROS 2 topics) without an API key.

Example plant below: kinematic ICR skid-steer (lateral velocity = slip * yaw_rate).
For full nonlinear slip/drag or hardware-calibrated models, run SysID from your
own robot logs first (see https://autotunempc.com/examples).
"""

from __future__ import annotations

import argparse
import base64
import json
import sys
import urllib.parse
from pathlib import Path

from client import call, get

TARGETS = (
    "casadi_python",
    "acados_python",
    "ros2_node",
    "ros2_package",
    "ros2_cpp_package",
    "tinympc_c",
    "tinympc_micropython",
)


def payload(target: str) -> dict:
    body: dict = {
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
    parser = argparse.ArgumentParser(
        description="Preview (free) or download (paid) a standalone script, ROS 2 package, or MCU solver."
    )
    parser.add_argument("--target", choices=TARGETS, default="ros2_cpp_package")
    parser.add_argument("--out", default=".", help="Directory or output path for the downloaded file.")
    parser.add_argument(
        "--preview",
        action="store_true",
        help="Call free GET /v1/export/preview (file tree & topics only, no API key required).",
    )
    args = parser.parse_args()

    if args.preview:
        qs = urllib.parse.urlencode(
            {
                "plant": "icr_skid_steer",
                "target": args.target,
                "nav2_plugin": "true" if args.target == "ros2_cpp_package" else "false",
            }
        )
        status, raw = get(f"/v1/export/preview?{qs}", authenticated=False)
        print(status)
        print(raw)
        if status >= 400:
            raise SystemExit(1)
        return

    route = (
        "/v1/export/ros2-package"
        if args.target == "ros2_package"
        else ("/v1/export/ros2-cpp-package" if args.target == "ros2_cpp_package" else "/v1/export")
    )
    status, raw = call(route, payload(args.target), authenticated=True)
    if status >= 400:
        print(status, file=sys.stderr)
        print(raw, file=sys.stderr)
        raise SystemExit(1)

    body = json.loads(raw)
    default_names = {
        "ros2_cpp_package": "autotunempc_cpp_controller.zip",
        "ros2_package": "autotunempc_controller.zip",
        "tinympc_c": "autotunempc_tinympc_c.zip",
        "tinympc_micropython": "autotunempc_tinympc_micropython.py",
    }
    filename = str(body.get("filename") or default_names.get(args.target, "mpc_controller.py"))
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
