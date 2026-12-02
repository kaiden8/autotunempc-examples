# AutoTuneMPC Examples

Runnable ROS 2 sample package and zero-dependency Python API examples for **[AutoTuneMPC](https://autotunempc.com)**—a nonlinear corridor MPC workbench, Optuna weight tuner, CSV system identification engine, and ROS 2 Humble/Jazzy code generator.

- **Interactive browser sandbox:** https://autotunempc.com/try
- **API docs & agent skill:** https://autotunempc.com/SKILL.md
- **Support:** support@autotunempc.com

## 1. ROS 2 Sample Package (`ros2/autotunempc_sample`, Apache-2.0)

Buildable ROS 2 Humble/Jazzy unicycle NMPC package with a vendored kinodynamic planner, compiled C oracle (`gcc -O3`), starter robot URDF (`urdf/robot.urdf`), pre-configured RViz2 layout (`rviz/mpc_controller.rviz`), Nav2 bridge launch, `/odom` watchdog, actuator delay FIFO, and 15 offline smoke tests.

### Native ROS 2 Build

```bash
mkdir -p ~/ros2_ws/src
git clone https://github.com/kaiden8/autotunempc-examples.git ~/ros2_ws/src/autotunempc-examples
cd ~/ros2_ws
colcon build --packages-select autotunempc_sample
source install/setup.bash
python3 -m pytest -q src/autotunempc-examples/ros2/autotunempc_sample/test/test_smoke.py
```

See [`ros2/autotunempc_sample/README.md`](ros2/autotunempc_sample/README.md) for Nav2 bridge usage, `sqp_rti` C-codegen flags, and `hooks.py` customization.

### Build & Verify in Docker (Recommended)

`ros2/Dockerfile` builds on `osrf/ros:humble-desktop` with `casadi`, `scipy`, `pytest`, `robot_state_publisher`, `rviz2`, the compiled `autotunempc_sample` package, and the kinematic test harness (`ros2/sim/fake_sim.py` and `ros2/sim/verify_controller.py`).

```bash
# 1) Build the reusable ROS 2 Humble demo image once
docker build -t autotunempc-ros2:humble -f ros2/Dockerfile .

# 2) Run all 15 unit/smoke tests + 4 closed-loop verification scenarios headlessly
docker run --rm autotunempc-ros2:humble bash -ec '
  python3 -m pytest -q src/autotunempc_sample/test/test_smoke.py
  python3 /ws/sim/fake_sim.py &
  SIM_PID=$!
  ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=false &
  LAUNCH_PID=$!
  sleep 4
  set +e
  python3 /ws/sim/verify_controller.py
  STATUS=$?
  kill $LAUNCH_PID $SIM_PID 2>/dev/null || true
  exit $STATUS
'
```

*(If Docker Compose is installed, `docker compose run --rm ros2-humble` runs the same headless verification.)*

**What `verify_controller.py` tests:**
- `1_straight_2m` — 2 m straight step response, verifying settling speed and centimeter-level XY/yaw accuracy.
- `2_left_turn_90` — 90° curved maneuver with heading alignment under forward-only velocity bounds (`v >= 0`).
- `3_obstacle_avoid` — dynamic replanning and safe-corridor clearance around a disk obstacle placed directly on the line of sight.
- `4_blocked_goal` — fail-safe interlock: places an obstacle directly over the goal and verifies `/planner` publishes `plan_ok=False` while `mpc_node` commands a zero-velocity safe stop.

### Interactive Visualization in RViz2 (Zero Setup)

Launching with `rviz:=true` starts `robot_state_publisher` (rendering the starter URDF on `/robot_description`) and opens RViz2 pre-configured with `Fixed Frame: odom`, `Target Frame: base_link`, Grid, TF, RobotModel, Odometry, Goal Pose (`/goal_pose`), Planned Path (`/mpc/planned_path`), MPC Horizon (`/mpc/horizon`), and red cylinder Obstacles (`/mpc/obstacles_markers`).

```bash
xhost +local:docker
docker run --rm -it --name autotunempc_demo \
  --network host \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  autotunempc-ros2:humble bash -c '
    python3 /ws/sim/fake_sim.py &
    exec ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=true
  '
```

While RViz2 is open:
- Click **2D Goal Pose** in the top toolbar and drag anywhere on the grid to send a target pose.
- Run the 4-scenario verification live on screen from a second terminal:
  ```bash
  docker exec autotunempc_demo /ros_entrypoint_ws.sh python3 /ws/sim/verify_controller.py
  ```
- Spawn a persistent `0.4 m` radius obstacle cylinder at `(2.0, 0.0)` (publish `poses: []` to clear it):
  ```bash
  docker exec autotunempc_demo /ros_entrypoint_ws.sh \
    ros2 topic pub --once /obstacles geometry_msgs/msg/PoseArray \
    "{header: {frame_id: 'odom'}, poses: [{position: {x: 2.0, y: 0.0, z: 0.4}, orientation: {w: 1.0}}]}"
  ```

## 2. Python API Quickstart (Stdlib Only)

| Script | Route | Auth | What it does |
| --- | --- | --- | --- |
| `validate.py` | `POST /v1/validate` | Free | Checks shapes, bounds, and controllability before solving |
| `export_controller.py` | `POST /v1/export` | Free (`casadi_python`, `acados_python`); Key (`ros2_node`) | Downloads a standalone kinematic ICR skid-steer controller |
| `sysid_example.py` | `POST /v1/sysid` | Free | Fits discrete linear `A`, `B`, `dt`, and `fit_error` from `(t, u, y)` logs |
| `differential_drive.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the differential-drive benchmark |
| `battery_peak_shaving.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the battery peak-shaving benchmark |
| `root_zone_irrigation.py` | `POST /v1/templates/autotune` | `AUTOTUNE_API_KEY` | Runs 12-trial Optuna tuning on the 3-layer soil moisture benchmark |

> **Why do the last three scripts require a key?** All scripts in this repo are MIT-licensed, editable client examples—you are never paying for locked code. `validate.py` and `sysid_example.py` hit free endpoints, while the three benchmark scripts call `POST /v1/templates/autotune` to run a 12-trial Optuna optimization loop on the server. Edit them freely to change `max_trials`, save the returned `Q`/`R`/`Rd`/`Qf` weights, or pass those weights into `export_controller.py`. (Template dynamics and bounds are fixed for benchmark reproducibility; to tune custom dynamics, bounds, or obstacles, send your plant JSON to `POST /v1/autotune`.)

```bash
# Run free Python API checks + execute exported CasADi controller in Docker
docker run --rm -v "\$(pwd):/work" -w /work python:3.12-slim bash -c '
  python3 validate.py &&
  python3 sysid_example.py &&
  python3 export_controller.py --target casadi_python --out /tmp/mpc_out &&
  pip install --root-user-action=ignore -q casadi numpy &&
  python3 /tmp/mpc_out/mpc_controller.py
'

# Or run directly on your host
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

- **Free (no key):** `/try` browser workbench, `POST /v1/validate`, `POST /v1/sysid`, `GET /v1/export/preview`, and standalone `casadi_python` / `acados_python` exports.
- **Early Hardware Builder Pack ($15 one-time, no subscription):** `250` solves + `10` autotunes (1 autotune credit covers `/v1/autotune`, `/v1/templates/autotune`, `/v1/sysid/fit`, or a ROS 2 export). Get a key at https://autotunempc.com/try.
- **x402 pay-per-call (Base USDC):** `POST /v1/solve` (`$0.02`), `POST /v1/autotune` / `/v1/sysid/fit` / ROS 2 export (`$1.50`), `POST /v1/templates/autotune` (`$2.00`).

`X-API-Key` is the human door. HTTP `402` + `PAYMENT-SIGNATURE` is the agent door.
