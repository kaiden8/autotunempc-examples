# AutoTuneMPC Examples

Runnable ROS 2 sample package and zero-dependency Python API examples for **[AutoTuneMPC](https://autotunempc.com)**—a nonlinear corridor MPC workbench, Optuna weight tuner, CSV system identification engine, and ROS 2 Humble/Jazzy code generator.

* **Interactive browser sandbox:** https://autotunempc.com/try
* **API docs & agent skill:** https://autotunempc.com/SKILL.md
* **Support:** support@autotunempc.com

## 1. ROS 2 Sample Package (`ros2/autotunempc_sample`, Apache-2.0)

Buildable ROS 2 Humble/Jazzy unicycle NMPC package with a vendored kinodynamic planner, compiled C oracle (`gcc -O3`), Nav2 bridge launch, `/odom` watchdog, actuator delay FIFO, and 15 offline smoke tests.

```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/kaiden8/autotunempc-examples.git ~/ros2_ws/src/autotunempc-examples
cd ~/ros2_ws
colcon build --packages-select autotunempc_sample
source install/setup.bash
python3 -m pytest -q src/autotunempc-examples/ros2/autotunempc_sample/test/test_smoke.py
```

See [`ros2/autotunempc_sample/README.md`](ros2/autotunempc_sample/README.md) for Nav2 bridge usage, `sqp_rti` C-codegen flags, and `hooks.py` customization.

## 2. Python API Quickstart (Stdlib Only)

| Script | Route | Auth | What it does |
| --- | --- | --- | --- |
| `validate.py` | `POST /v1/validate` | Free | Checks shapes, bounds, and controllability before solving |
| `export_controller.py` | `POST /v1/export` | Free (`casadi_python`, `acados_python`); Key (`ros2_node`) | Downloads a standalone kinematic ICR skid-steer controller |
| `sysid_example.py` | `POST /v1/sysid` | Free | Fits discrete linear `A`, `B`, `dt`, and `fit_error` from `(t, u, y)` logs |
| `differential_drive.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the differential-drive benchmark |
| `battery_peak_shaving.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the battery peak-shaving benchmark |
| `root_zone_irrigation.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the 3-layer soil moisture benchmark |

```bash
# Free examples (no key required)
python3 validate.py
python3 export_controller.py --target casadi_python --out /tmp/mpc_out
python3 sysid_example.py

# Paid template autotune (1 autotune credit)
export AUTOTUNE_API_KEY='mpc_...'
python3 differential_drive.py
```

## 3. MCP & Coding Agents

```bash
claude mcp add --transport http autotunempc https://api.autotunempc.com/mcp
```

## Pricing & Access

* **Free (no key):** `/try` browser workbench, `POST /v1/validate`, `POST /v1/sysid`, `GET /v1/export/preview`, and standalone `casadi_python` / `acados_python` exports.
* **Early Hardware Builder Pack ($15 one-time, no subscription):** `250` solves + `10` autotunes (1 autotune credit covers `/v1/autotune`, `/v1/templates/autotune`, `/v1/sysid/fit`, or a ROS 2 export). Get a key at https://autotunempc.com/try.
* **x402 pay-per-call (Base USDC):** `POST /v1/solve` (`$0.02`), `POST /v1/autotune` / `/v1/sysid/fit` / ROS 2 export (`$1.50`), `POST /v1/templates/autotune` (`$2.00`).

`X-API-Key` is the human door. HTTP `402` + `PAYMENT-SIGNATURE` is the agent door.
