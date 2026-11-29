# AutoTuneMPC examples

Interactive browser sandbox: https://autotunempc.com/try

Site: https://autotunempc.com
Skill: https://autotunempc.com/SKILL.md

```bash
claude mcp add --transport http autotunempc https://api.autotunempc.com/mcp
```

## ROS 2 sample package (Apache-2.0)

`ros2/autotunempc_sample/` is a complete, buildable ROS 2 Humble/Jazzy unicycle MPC package with vendored planner, Nav2 launch bridge, `odom` watchdog, and smoke tests.

```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/kaiden8/autotunempc-examples.git ~/ros2_ws/src/autotunempc-examples
cd ~/ros2_ws
colcon build --packages-select autotunempc_sample
source install/setup.bash
python3 -m pytest -q src/autotunempc-examples/ros2/autotunempc_sample/test/test_smoke.py
```

## Python API quickstart (30 seconds)

```bash
python3 validate.py
python3 export_controller.py
python3 sysid_example.py
export AUTOTUNE_API_KEY='paste the pack key'
python3 differential_drive.py
python3 battery_peak_shaving.py
python3 root_zone_irrigation.py
```

`validate.py`, `export_controller.py`, and `sysid_example.py` are free and need no key. `validate.py` calls `POST /v1/validate`. `export_controller.py` calls `POST /v1/export`. `sysid_example.py` calls `POST /v1/sysid`. The other three call paid `POST /v1/templates/autotune` and read `AUTOTUNE_API_KEY` from the environment. Nothing in this repo contains a key.

`export_controller.py` targets are `casadi_python` (default), `ros2_node`, and `acados_python`. The ICR plant is kinematic only.

`sysid_example.py` sends `{"samples": [{"t", "u", "y"}, ...]}` and returns `A`, `B`, `dt`, and `fit_error`.

## Pricing

* **Early Hardware Builder Pack ($15 one-time):** 250 solves + 10 autotunes (no subscription). Get a key at https://autotunempc.com/try.
* **x402 pay-per-call:** solve `$0.02`, autotune `$1.50`, template autotune `$2.00`.

`X-API-Key` is the human door. A `402` plus `PAYMENT-SIGNATURE` is the agent door.

API: https://api.autotunempc.com
MCP: https://api.autotunempc.com/mcp
