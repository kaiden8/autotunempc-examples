---
name: autotunempc
description: >-
  Constrained nonlinear MPC, Composite-CBF safety filtering, 4WD skid-steer SysID,
  Optuna/TITAN/IFT autotuning, zero-Python ROS 2 Nav2 C++20 acados SQP-RTI packages,
  and ANSI C99 TinyMPC STM32/ESP32 bundles over HTTPS JSON, MCP, and x402 Base USDC.
  Use when tuning or deploying ROS 2/Nav2 controllers, diagnosing skid-steer yaw scrub
  or actuator delay, verifying MCU SRAM/WCET feasibility, or exporting C++20/C99 MPC.
---

# AutoTuneMPC (v1.5.0)

Use AutoTuneMPC for constrained receding-horizon MPC solves, drive-log SysID, Composite-CBF safety filtering, Pareto weight sweeps, Optuna/TITAN/IFT autotuning, and zero-DRM C++20 ROS 2 Nav2 or ANSI C99 TinyMPC controller export. A local matrix update or sensor read does not need this API.

- Base URL: https://api.autotunempc.com
- Site: https://autotunempc.com
- Full Cookbook & 3 End-to-End Recipes: https://api.autotunempc.com/llms-full.txt
- Agent Index: https://api.autotunempc.com/llms.txt
- Sim-to-Real Quickstart: https://autotunempc.com/docs/sim-to-real-quickstart
- External ROS 2 Jazzy + BARN Benchmark Repo (400 trials, engine 70b0d17): https://github.com/kaiden8/autotunempc-nav2-bench
- 4WD Skid-Steer Benchmarks: https://autotunempc.com/benchmarks#skid-steer-headland
- OpenAPI Spec: https://api.autotunempc.com/openapi.json
- x402 Discovery: https://api.autotunempc.com/.well-known/x402
- MCP Server Card: https://api.autotunempc.com/.well-known/mcp.json
- A2A Agent Card: https://api.autotunempc.com/.well-known/agent-card.json
- Agentic Resource Discovery: https://api.autotunempc.com/.well-known/ard.json

## Procedural Workflow

The ladder is Validate (free), then Solve, then Autotune.

1. **Discover & Validate (Free):** Call `GET /v1/presets/hardware` (or `POST /v1/validate` with your plant) to confirm dimensions, bounds, and positive-definite cost Hessians without charge. Preview closed-loop motion free via `POST /v1/simulate` (note: host preview uses CasADi/IPOPT; exported C++20 `acados` SQP-RTI solves in ~1.88 ms mean).
2. **Explore Trade-offs Free (`POST /v1/pareto/explore`):** Sweep tracking RMSE vs smoothness/chatter before or alongside autotuning; inspect `pareto_profiles` (`tight_tracking`, `balanced`, `smooth`) and check `reachability_warning` on short sandbox rollouts.
3. **Tier 1 Micro-Utilities ($0.02-$0.05 Base USDC or 1 solve credit):** `POST /v1/solve` ($0.02, pass `session_id` for warm-start reuse), `POST /v1/safety/cbf-filter` ($0.02), `POST /v1/mcu/feasibility` ($0.02), `POST /v1/safety/trajectory-audit` ($0.05), `POST /v1/sysid/diagnose` ($0.05; `yaw_scrubbing_ratio = 1 - |w_actual/w_cmd|`).
4. **Tier 2 Compute & Tuning:** `POST /v1/sysid/fit` ($0.25 or 5 solve credits; pipe returned `system_parameters` directly into `/v1/validate`/`/v1/solve`), `POST /v1/sysid/residual-fit` ($0.50 or 10 solve credits; deploy only when `recommended_to_deploy == true`), `POST /v1/verify/sil-gauntlet` ($0.50 or 10 solve credits), `POST /v1/autotune` ($1.00 or 1 autotune credit; 3 for `tier3_titan`).
5. **Poll & Export Free (`GET /v1/jobs/{job_id}` -> `POST /v1/autotune/{job_id}/export`):** Follow `poll_url` (or pass header `X-Job-Token`) until `status == 'complete'`, then export free in any of the 7 targets. Standalone paid exports (`POST /v1/export`, `/v1/export/ros2-package`, `/v1/export/ros2-cpp-package`) cost $1.50; template autotuning (`/v1/templates/autotune`) costs $2.00.
   - Single-file targets (`code`): `casadi_python`, `acados_python`, `ros2_node`, `tinympc_micropython`.
   - Zip archive targets (`archive_base64`, `encoding='base64'`, `code=''`): `ros2_package`, `ros2_cpp_package`, `tinympc_c`.

## Authentication & Billing

- X-API-Key and x402 are the same gate. A pack key in header `X-API-Key` and an x402 Base USDC payment (`eip155:8453`) both authorize paid routes. With no key or insufficient credits, paid routes return HTTP 402 with Base64 `PAYMENT-REQUIRED`.
- Early Hardware Builder Pack: $15.00 one-time (250 solve credits + 10 autotune credits; exports bundle `LICENSE-INDIE-RD.txt` for non-commercial single-robot R&D, as do $1.50 x402 exports). Commercial Fleet License: $499 one-time (5,000 solve credits + 100 autotune credits; exports bundle `LICENSE-COMMERCIAL.txt` for commercial fleets). One-time payment. No subscriptions, no license servers, no phone-home DRM. You own every exported script, tuned weight set, and ROS 2 package forever. If the exported zip fails colcon build on ROS 2 Humble/Jazzy or disagrees with simulator telemetry, email the build log for a fix or 100% refund.
- Credit & tuning semantics: HTTP 200 spends a solve credit, including status infeasible, suboptimal_timeout, suboptimal_acceptable and suboptimal_inaccurate. HTTP 422 and HTTP 429 are not charged. Without kpi.certification_tier, POST /v1/autotune tunes on the single scenario in the request. It has no scenario bank and no never-worse check, so the result is the best trial of that study. POST /v1/templates/autotune returns the tuned weights in that response (fixed sampler seed of 7).
- Set `AUTOTUNE_API_KEY=YOUR_API_KEY` and send that value in the `X-API-Key` header.

## Advanced Autotune, Runtime Budgets & Pareto Fronts

- Free Pareto-Front Exploration (`POST /v1/pareto/explore`): sweep tracking RMSE vs smoothness/chatter trade-offs (anisotropic Q/R/Rd/Qf scales or `performance_variables` z = G x + H u) in <= 5 s (single-goal) to <= 20 s (multi-waypoint) before or alongside autotuning; returns `pareto_front`, named `pareto_profiles` (`tight_tracking`, `balanced`, `smooth`), and ready-to-export Python/C++20 payloads. If `x_ref` cannot physically be reached in capped sandbox steps at `v_max`, a `reachability_warning` explains why RMSE stays elevated.
- Free Sandbox Autotune (`POST /v1/sandbox/autotune`): 15 trials, 20 s wall budget, 25 steps, N <= 24, 3 runs/hr/IP (no export unlock). Returns `job_id`, `job_token`, `poll_url`, and optional `reachability_warning`.
- Paid Async Autotune (`POST /v1/autotune`, $1.00 Base USDC or 1 autotune credit; 3 for `tier3_titan`) advanced `kpi` options:
  - `tuner_mode`: `titan` (default constrained GP-BO/Optuna), `ift` (differentiable MPC via implicit KKT gradients), or `hybrid` (TITAN warm-start + IFT local polish).
  - `enable_ift_polish`: boolean (default false) to run log-space IFT polish (`ift_max_iters`, 1..50) on TITAN's best trial (kept only on strict KPI improvement).
  - `training_difficulty`: `standard` (+20% mismatch), `hard` (+30% mismatch, +1 delay / 2x load), or `extreme` (+40% mismatch, +2 delay / 3x load).
  - `adaptive_extend`: boolean (default false) to extend GP-BO trials within `timeout_seconds` until `target_improvement_pct` over `initial_weights` is achieved.
  - `curriculum`: optional declarative 1-4 stage training/validation/held-out scenario bank (<= 40 total trials, <= 120 s `curriculum.timeout_seconds`).
  - `certification_tier` (Graduated TITAN Certification; overrides `kpi.max_optuna_trials` and `kpi.timeout_seconds`):
    - Standard (no tier): 1..40 trials, `kpi.timeout_seconds` up to 120 s (typical wall time 10-90 s); poll every 2-5 s.
    - `sandbox_preview`: 15 trials (WARMUP), 60 s cap (typical 15-45 s); poll every 2-3 s.
    - `tier1_bench`: 80 trials (WARMUP -> BOOTSTRAP), 480 s cap (typical 2-8 min); poll every 5-10 s.
    - `tier2_gauntlet`: 220 trials (WARMUP -> BOOTSTRAP -> STRESS_TRACK), 1200 s cap (typical 6-20 min); poll every 10-15 s.
    - `tier3_titan`: 500 trials (WARMUP -> BOOTSTRAP -> STRESS_TRACK -> TITAN + 3-seed CVaR + Final Exam), 2700 s cap (typical 15-45 min); poll every 10-15 s.
- Polling & Free Export: `POST /v1/autotune` returns `job_id`, `job_token` (when enforced), and ready-to-call `poll_url` (`/v1/jobs/{job_id}?job_token=...`). Poll `GET /v1/jobs/{job_id}?job_token=...` (or header `X-Job-Token`) until `status` is `complete` or `failed`, then call free `POST /v1/autotune/{job_id}/export` with any of the 7 export targets.

## v1.5 Skid-Steer ROC, Online Terrain Adaptation & RT Telemetry Stack

- 5-state C-infinity ROC icr_skid_steer plant ([x, y, theta, v_eff, omega]): models longitudinal/yaw drivetrain lag (tau_v, tau_omega), lateral ICR offset (slip), wide-turn effective track-width scrub (track_width_factor), and smooth radius-of-curvature (ROC) scrub growth (roc_delta_chi, roc_transition_radius_m, roc_delta_x_icr) via phi(v, w) = w^2 / (w^2 + (v / R_c)^2 + 0.05^2).
- Multi-radius SysID 3-way holdout gate: fit_plant_from_log.py (--plant icr_skid_steer --loss-mode multistep) and POST /v1/sysid/fit score diff_drive vs constant_icr vs roc_icr on chronological holdout rollouts (diagnostics.baseline_comparison) with an automatic 2% 15-step holdout parsimony gate that snaps unexcited ROC/secondary terms to 0.0; non-inverse-crime multi-radius Pacejka verification cuts 15-step holdout RMSE by -53.6% vs constant_icr and -94.6% vs diff_drive.
- Live alpha_terrain adaptation via acados runtime parameter p (AUTOTUNEMPC_HAS_TERRAIN_PARAM=1): enable_online_terrain_adaptation runs TerrainIcrAdapter (zero-alloc delay-aligned 1D RLS with excitation/bump gates, bounded alpha_terrain in [0.6, 2.0]) and updates OffsetFreePredictor so DOB and terrain adaptation coexist without fighting; dry-to-wet soil transition verification cuts wet-soil RMSE by -28.0% and max error by -44.0% (allocs == 0).
- skid_steer_odom_node (SkidSteerOdomEstimator): drop-in C++20 odometry node for robot_localization using bias-compensated IMU gyro heading, 4-wheel intra-side unloading rejection, and Huber/IRLS slip- & bump-inflated twist covariance; torture test cuts speed RMSE by -93.3% and yaw-rate RMSE by -99.3% vs diff_drive_controller (allocs == 0).
- Phase 3 RT jitter telemetry & PREEMPT_RT hooks: pre-allocated zero-alloc ring buffer (jitter_log_csv_path, jitter_ring_capacity, flushed on deactivate/cleanup), live /mpc/health loop metrics, non-fatal mlockall (enable_mlockall) and SCHED_FIFO (rt_priority) hooks, plus scripts/plot_rt_jitter.py to separate OS/DDS jitter from solver latency (allocs == 0).
- Public guides & benchmarks: Sim-to-Real Quickstart at https://autotunempc.com/docs/sim-to-real-quickstart, 400-trial v1.5.0 (70b0d17) ROS 2 Jazzy + Clearpath Jackal Dynamic & 50-World BARN external benchmark at https://github.com/kaiden8/autotunempc-nav2-bench (250-trial Dynamic: 44/50 = 88.0% AutoTuneMPC + C++20 LiDAR tracker at 17.5 + 2.0 = 19.5% CPU vs 18/50 = 36.0% Scan-Only / stock MPPI B=1000 at 19.2% CPU and 12/50 = 24.0% stock RPP, 0 ACADOS_MINSTEP, segregated Tier-3 GT oracle 47/50 = 94.0% at 17.8% CPU; 150-trial static 50-world BARN: stock RPP wins 43/50 = 86.0% vs 42/50 = 84.0% AutoTuneMPC at 37.21/33.61 s succeeded and 45.71/34.01 s all-trial mean/med and 39/50 = 78.0% MPPI), and 4WD Headland U-Turn results at https://autotunempc.com/benchmarks#skid-steer-headland (3.45 cm headland RMSE / 7.22 cm max, 25.1 cm min OBB clearance, 2.88 / 5.54 / 8.89 ms latency, 19.3% CPU, allocs == 0 across 12/12 trials; RPP/DWPP win compute at 1.23-1.28 ms and MPPI wins crop-row CTE at 1.54 cm and command smoothness at 0.18 / 0.41).

## Free & Account Endpoints (20 Routes — Matched to /openapi.json)

- Validation, Simulation, Planning & Discovery (No API Key, No x402 Payment):
  - GET https://api.autotunempc.com/health: service liveness check.
  - POST https://api.autotunempc.com/v1/validate: free plant, bounds, and cost-Hessian check before paying.
  - POST https://api.autotunempc.com/v1/validate/model: free validation for autotune, template, or curriculum payloads.
  - POST https://api.autotunempc.com/v1/simulate: free bounded IPOPT closed-loop rollout.
  - POST https://api.autotunempc.com/v1/certify: free closed-loop stress certification preview.
  - POST https://api.autotunempc.com/v1/sysid: free discrete linear A, B fit from (t, u, y) samples.
  - POST https://api.autotunempc.com/v1/pareto/explore: free performance_variables z = G x + H u Pareto sweep.
  - POST https://api.autotunempc.com/v1/plan/path: free kinodynamic Hybrid A* / corridor path planner preview.
  - POST https://api.autotunempc.com/v1/sandbox/autotune: free bounded 15-trial WARMUP autotune preview (no export unlock).
  - GET https://api.autotunempc.com/v1/presets/hardware: list verified hardware presets (turtlebot4, clearpath_jackal, f1tenth_ackermann, generic_rover).
  - GET https://api.autotunempc.com/v1/presets/hardware/{preset_id}: fetch one hardware preset envelope.
  - GET https://api.autotunempc.com/v1/courses/procedural: fetch procedural benchmark course definitions.
  - GET https://api.autotunempc.com/v1/export/preview: redacted ROS 2 package manifest & metadata preview.
- Job Polling & Completed Job Export (Free with X-Job-Token from POST /v1/autotune):
  - GET https://api.autotunempc.com/v1/jobs/{job_id}: poll async autotune job status and result.
  - POST https://api.autotunempc.com/v1/autotune/{job_id}/export: export a standalone script, ROS 2 Python/C++20 package, or TinyMPC bundle from a finished paid job (no second charge).
- Prepaid Pack Checkout & Saved Weights (Checkout free; Balance/Weights require X-API-Key):
  - POST https://api.autotunempc.com/v1/packs/checkout: Stripe Checkout for the $15 Early Hardware Builder Pack (default) or $499 Commercial License (?pack=commercial_499).
  - GET https://api.autotunempc.com/v1/packs/checkout/{session_id}: claim the pack X-API-Key for 60 minutes after issue.
  - GET https://api.autotunempc.com/v1/packs/balance: inspect remaining solve and autotune credits (requires X-API-Key).
  - GET https://api.autotunempc.com/v1/weights: list saved tuned weight sets for the API key (requires X-API-Key).
  - DELETE https://api.autotunempc.com/v1/weights/{job_id}: delete a saved tuned weight set (requires X-API-Key).

## Paid Endpoints (13 x402 Routes — X-API-Key Pack Key or x402 Base USDC)

- All 13 paid x402 POST routes accept either x402 Base USDC (eip155:8453) or X-API-Key pack credits (exact 1:1 parity with /openapi.json):
- Tier 1 Micro-Utilities (1 solve credit or $0.02-$0.05 Base USDC):
  - POST https://api.autotunempc.com/v1/solve ($0.02): one constrained MPC step.
  - POST https://api.autotunempc.com/v1/safety/cbf-filter ($0.02): Composite-CBF + Clamped ACI velocity safety filter.
  - POST https://api.autotunempc.com/v1/safety/trajectory-audit ($0.05): kinematic, slew, and moving-obstacle trajectory audit.
  - POST https://api.autotunempc.com/v1/sysid/diagnose ($0.05): dead-time lag, sign flips, and yaw-scrubbing telemetry diagnosis.
  - POST https://api.autotunempc.com/v1/mcu/feasibility ($0.02): TinyMPC SRAM/Flash and WCET Hz ceiling anchored to physical STM32/ESP32 benchmarks.
- Tier 2 Compute & Tuning ($0.25-$1.00 Base USDC): SysID fit uses 5 solve credits, residual fit and SIL gauntlet 10 each. Autotune uses 1 autotune credit (3 for tier3_titan).
  - POST https://api.autotunempc.com/v1/sysid/fit ($0.25): nonlinear plant physics & actuator delay fit (including 5-state ROC icr_skid_steer 3-way holdout gate).
  - POST https://api.autotunempc.com/v1/sysid/residual-fit ($0.50): OOD-gated residual MLP/RFF fit with strict chronological holdout (metrics + gate radii only).
  - POST https://api.autotunempc.com/v1/verify/sil-gauntlet ($0.50): 4-gauntlet closed-loop stress verification of candidate (Q, R, N) weights.
  - POST https://api.autotunempc.com/v1/autotune ($1.00): Optuna/TITAN closed-loop weight autotuning (returns job_id + job_token).
- Tier 3 Zero-DRM Codegen & Templates (1 autotune credit or $1.50-$2.00 Base USDC):
  - POST https://api.autotunempc.com/v1/export ($1.50): standalone CasADi/acados/TinyMPC/ROS 2 export.
  - POST https://api.autotunempc.com/v1/export/ros2-package ($1.50): Python ROS 2 colcon package zip.
  - POST https://api.autotunempc.com/v1/export/ros2-cpp-package ($1.50): zero-Python C++20 ROS 2 Lifecycle + Nav2 plugin package zip (acados SQP-RTI + skid_steer_odom_node + RT jitter telemetry).
  - POST https://api.autotunempc.com/v1/templates/autotune ($2.00): fixed-scenario template autotuning (differential_drive, battery_peak_shaving, root_zone_irrigation).
- The Early Hardware Builder Pack is $15.00 one-time (250 solve credits + 10 autotune credits, `LICENSE-INDIE-RD.txt` for non-commercial single-robot R&D; x402 $1.50 exports also bundle `LICENSE-INDIE-RD.txt`) via header X-API-Key. Commercial Fleet License is $499 one-time (5,000 solve credits + 100 autotune credits, `LICENSE-COMMERCIAL.txt` for commercial fleets).

## Quick Payloads & MCP Setup

Minimal `POST /v1/solve` payload (`double_integrator`; returns `u0`, `X_pred`, `U_pred`, `solve_time_ms`):
```json
{
  "system": {
    "kind": "nonlinear",
    "name": "double_integrator",
    "parameters": {
      "dt": 0.1
    },
    "N": 8,
    "u_min": [
      -2.0
    ],
    "u_max": [
      2.0
    ],
    "du_min": [
      -1.0
    ],
    "du_max": [
      1.0
    ]
  },
  "x0": [
    0.0,
    0.0
  ],
  "x_ref": [
    0.4,
    0.0
  ],
  "Q": [
    [
      10.0,
      0.0
    ],
    [
      0.0,
      2.0
    ]
  ],
  "R": [
    [
      0.1
    ]
  ],
  "Rd": [
    [
      0.1
    ]
  ],
  "Qf": [
    [
      20.0,
      0.0
    ],
    [
      0.0,
      4.0
    ]
  ]
}
```
Example response: `{"success": true, "status": "optimal", "u0": [0.999999523855359]}`.

Connect via MCP (Streamable HTTP, `serverInfo.name = AutoTuneMPC`, 19 tools):
```bash
claude mcp add --transport http autotunempc https://api.autotunempc.com/mcp --header "X-API-Key: ${AUTOTUNE_API_KEY}"
```
```json
{"mcpServers":{"autotunempc":{"type":"http","url":"https://api.autotunempc.com/mcp","headers":{"X-API-Key":"${AUTOTUNE_API_KEY}"}}}}
```
```toml
[mcp_servers.autotunempc]
url = "https://api.autotunempc.com/mcp"
```

See https://api.autotunempc.com/llms-full.txt for all 33 routes and 3 full end-to-end recipes (TurtleBot 4 Nav2 C++20, 4WD Skid-Steer SysID, and ESP32-S3 TinyMPC C99).
