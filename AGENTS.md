# AGENTS.md

Concise guide for AI coding agents working in `kaiden8/autotunempc-examples`.

## What This Repository Is

Public Apache-2.0 examples, runnable stdlib-only API/x402 client scripts, MCP config templates, a `.db3`/`.mcap` rosbag-to-SysID CSV converter (`tools/rosbag_to_sysid_csv.py`), a 4WD skid-steer ROS 2 / Nav2 configuration pack, a C++20 2D LiDAR dynamic-obstacle tracker (`ros2/lidar_obstacle_tracker_cpp/`), a Dockerized ROS 2 Humble unicycle reference package, and the official Agent Skill for **AutoTuneMPC** (`v1.5.0`, engine `70b0d17`, `https://api.autotunempc.com`).

- **Agent Skill (canonical API & MCP workflow):** `skills/autotunempc/SKILL.md` (mirror of `https://autotunempc.com/SKILL.md`)
- **External 400-Trial ROS 2 Jazzy + BARN Benchmark (`v1.5.0`, `70b0d17`):** `https://github.com/kaiden8/autotunempc-nav2-bench`
- **Hosted API & Discovery:**
  - OpenAPI: `https://api.autotunempc.com/openapi.json`
  - Full Cookbook (33 routes + 3 end-to-end recipes): `https://api.autotunempc.com/llms-full.txt`
  - Agent Index: `https://api.autotunempc.com/llms.txt`
  - MCP (Streamable HTTP, 19 tools): `https://api.autotunempc.com/mcp` (`/.well-known/mcp.json`)
  - x402 v2 Catalog & A2A Agent Card: `https://api.autotunempc.com/.well-known/x402`, `https://api.autotunempc.com/.well-known/agent-card.json`

## Repository Layout

- `skills/autotunempc/SKILL.md` — Agent Skills specification with YAML frontmatter, pricing, and procedural workflow.
- `client.py` — Zero-dependency `urllib` HTTPS helper (`AUTOTUNE_API_BASE`, `AUTOTUNE_API_KEY` -> `X-API-Key`, `AUTOTUNE_PAYMENT_SIGNATURE` -> `PAYMENT-SIGNATURE`).
- Free example scripts (no key): `validate.py`, `sysid_example.py`, `export_controller.py --preview`.
- Paid example scripts (`X-API-Key` or x402 Base USDC): `safety_cbf_filter_example.py`, `mcu_feasibility_example.py`, `export_controller.py`, `differential_drive.py`, `battery_peak_shaving.py`, `root_zone_irrigation.py`.
- `tools/rosbag_to_sysid_csv.py` — Pure-Python `rosbags` / `rosbag2_py` converter turning `.db3` or `.mcap` drive logs into `t,x,y,yaw,vx,vy,wz,u0,u1` CSVs for `POST /v1/sysid/fit`.
- `skid_steer_4wd/` — 5-state ROC `icr_skid_steer` SysID artifact (`sysid_fit_example.json`), Nav2 `MpcNav2Controller` YAML (`nav2_params_skid_steer.yaml`), and `skid_steer_odom_node` + EKF YAML (`ekf_skid_steer_odom.yaml`).
- `ros2/lidar_obstacle_tracker_cpp/` — Apache-2.0 C++20 2D LiDAR clustering & Kalman dynamic-obstacle tracker publishing `sensor_msgs/PointCloud2` velocity tracks (`~2.0%` CPU).
- `ros2/autotunempc_sample/` + `ros2/Dockerfile` + `docker-compose.yml` — Apache-2.0 ROS 2 Humble/Jazzy/Kilted unicycle MPC + planner + 9-scenario Docker verification suite.
- `mcp_config.example.json` — Streamable HTTP MCP client config snippet.

## Commands & Verification

```bash
# Free API checks (Python stdlib only, no API key):
python3 validate.py
python3 sysid_example.py
python3 export_controller.py --target ros2_cpp_package --preview

# Syntax check all root Python scripts:
python3 -m py_compile *.py

# ROS 2 Humble Docker smoke + 9-scenario verification:
docker build -f ros2/Dockerfile -t autotunempc-ros2:humble .
docker compose run --rm ros2-humble
```

## Guardrails for Agents

1. **Follow the cost ladder:** Always start with free routes (`/v1/validate`, `/v1/presets/hardware`, `/v1/simulate`, `/v1/pareto/explore`, `/v1/export/preview`) before calling paid endpoints. Do not execute paid scripts unless credentials (`AUTOTUNE_API_KEY` or `AUTOTUNE_PAYMENT_SIGNATURE`) are explicitly provided for that task.
2. **Keep root scripts stdlib-only:** Do not add third-party Python dependencies to `client.py` or root example scripts.
3. **Keep `skills/autotunempc/SKILL.md` synced:** Treat `skills/autotunempc/SKILL.md` as a verbatim mirror of `https://autotunempc.com/SKILL.md`; sync updates from the API source rather than editing ad hoc.
4. **Public repo hygiene:** Never commit API keys, `.env` files, private engine code, or unverified benchmark numbers. Keep all safety disclaimers intact (offline tuning/codegen only; never a live hardware safety loop).
