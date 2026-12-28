# AutoTuneMPC — Examples, ROS 2 Demo & Hardware Benchmarks

**Zero-allocation C++20 `nav2_core::Controller` plugins (`acados` SQP / SQP-RTI) and bare-metal ANSI C99 MCU solvers (`TinyMPC`) — with SysID from rosbag logs and Pareto (`z = Gx + Hu`) auto-tuning.**

[![Live Workbench](https://img.shields.io/badge/Try_Live-69_Verified_Scenarios-10b981?style=for-the-badge)](https://autotunempc.com/try)
[![Audited Benchmarks](https://img.shields.io/badge/Benchmarks-Nav2_%2B_4_MCUs_%2B_SBC-0ea5e9?style=for-the-badge)](https://autotunempc.com/benchmarks)
[![Free Hardware Kits](https://img.shields.io/badge/Verify_On_Hardware-Free_Eval_Kits-6366f1?style=for-the-badge)](https://autotunempc.com/examples)
[![MCP Server](https://img.shields.io/badge/MCP_Server-19_Tools_%2B_x402_v2-f59e0b?style=for-the-badge)](https://autotunempc.com/llms.txt)

https://github.com/user-attachments/assets/3b67a29f-803b-4a32-a7e0-6e91da6ae1b3

<p align="center">
  <em>Click above to watch the <strong>65-second full-stack walkthrough</strong> (live <code>/try</code> Compare vs. Untuned, Ignition Gazebo Nav2, Pop-Up CBF+ACI dodge, LattePanda Sigma SBC, 4 physical MCUs, and MCP) on <a href="https://autotunempc.com/examples#walkthrough-video">autotunempc.com/examples</a>.</em>
</p>

## What's in This Repository (Apache-2.0)

This public repository (`v1.5.0`, engine `70b0d17`) contains runnable API and x402 client examples, MCP configuration snippets, the pure-Python [`.db3`/`.mcap` rosbag-to-SysID CSV converter](tools/rosbag_to_sysid_csv.py), an Apache-2.0 **C++ IMM LiDAR dynamic-obstacle tracker** ([`ros2/lidar_obstacle_tracker_cpp/`](ros2/lidar_obstacle_tracker_cpp/)), a **4WD Skid-Steer Field Rover example pack** ([`skid_steer_4wd/`](skid_steer_4wd/) — paired with the **[Sim-to-Real Quickstart Guide](https://autotunempc.com/docs/sim-to-real-quickstart)**), and an **Apache-2.0** ROS 2 Humble/Jazzy/Kilted unicycle reference demo ([`ros2/autotunempc_sample/`](ros2/autotunempc_sample/)) you can reproduce in Docker in ~2 minutes. For the standalone **400-trial ROS 2 Jazzy + Clearpath Jackal Dynamic & 50-World BARN external benchmark**, see **[kaiden8/autotunempc-nav2-bench](https://github.com/kaiden8/autotunempc-nav2-bench)**. Custom-plant auto-tuning, multi-plant codegen, and full safety stacks are hosted at **[autotunempc.com](https://autotunempc.com)**.

The tracker clusters `/scan` with Dietmayer adaptive thresholds, applies the full 3D LiDAR roll TF, merges leg pairs, and publishes IMM Kalman tracks with CV-mode velocity up to `2.4 m/s`. `/scan_static` masks moving returns for the Nav2 `global_costmap`.

---

## 3 Ways to Try AutoTuneMPC in 60 Seconds

The live workbench follows four steps: **Pick / Custom Robot / SysID sample log** → **Auto-Tune & Pareto** → **Stress & TITAN** → **Zero-DRM Export**.

### A. Interactive Browser Workbench (Zero Install)
Open **[autotunempc.com/try](https://autotunempc.com/try)** to run **69 verified scenarios** across 13 plant families (`turtlebot4`, `clearpath_jackal`, `f1tenth_ackermann`, `omni_mecanum`, `bluerov2_fossen`, quadrotors, cranes, thermal/process plants). Start from a preset or custom robot, load the sample SysID drive log, sweep Pareto weights (`z = Gx + Hu`), run stress / TITAN checks, then inspect a zero-DRM export. The page also includes one-click **"Compare vs. Untuned Baseline"** ghost trails.

### B. Verify on Your Own Hardware (Free Fixed-Plant Eval Kits)
Download our SHA-256-verified, fixed-plant (`turtlebot4`) bench evaluation kits from **[autotunempc.com/examples](https://autotunempc.com/examples)**:
- **Kit 1 — Bare-Metal ANSI C99 MCU Kit:** Verbatim fixed-plant `tinympc_solver.c/.h` + PlatformIO (`esp32s3`, `esp32c6`) and STM32 (`stm32l4s5`, `stm32g070`) timing harnesses (`1,984 B` SRAM, `allocs = 0`).
- **Kit 2 — ROS 2 C++20 Edge-SBC Kit:** Core zero-alloc C++20 `acados` package + `bench_1000ticks` (`20/50/100 Hz`) + safe read-only launch remapping `/cmd_vel -> /cmd_vel_autotunempc_test` (wheels-off-ground dry-run).
- **Kit 3 — BYO-Log Readiness Check ([`tools/rosbag_to_sysid_csv.py`](tools/rosbag_to_sysid_csv.py)):** Convert a 60-second `.db3` / `.mcap` drive log locally (`python3 tools/rosbag_to_sysid_csv.py --bag my_teleop_bag/ --cmd /cmd_vel --odom /odom --dt 0.05 --out drive_log.csv`) and inspect sample jitter, sign flips, and actuator lag before purchasing a custom export.
- **Apache-2.0 C++ IMM LiDAR Dynamic-Obstacle Tracker ([`ros2/lidar_obstacle_tracker_cpp/`](ros2/lidar_obstacle_tracker_cpp/)):** Dietmayer clustering, 3D roll TF projection, leg-merging, and IMM Kalman tracks that publish CV-mode velocity up to `2.4 m/s`, plus `/scan_static` masking for the Nav2 `global_costmap` (`~2.0%` single-core CPU).
- **4WD Skid-Steer Field Rover Pack ([`skid_steer_4wd/`](skid_steer_4wd/)):** Self-contained ROC `icr_skid_steer` SysID example JSON, Nav2 `MpcNav2Controller` YAML (online terrain adaptation + RT jitter ring buffer + `PREEMPT_RT` hooks), and `robot_localization` EKF + `skid_steer_odom_node` YAML paired with the **[Sim-to-Real Quickstart Guide](https://autotunempc.com/docs/sim-to-real-quickstart)**.

### C. Connect Your AI Coding Agent (MCP Server + x402 v2)
AutoTuneMPC exposes a **19-tool Streamable HTTP MCP server** at `https://api.autotunempc.com/mcp` with 8 free discovery/simulation/export tools and 11 penny-priced x402 v2 Base Mainnet USDC / `X-API-Key` tools (`$0.02–$2.00`, `provenance_sha256` included):

**Claude Code:**
```bash
claude mcp add --transport http autotunempc https://api.autotunempc.com/mcp
```

**Cursor / Windsurf / Claude Desktop** (also saved in [`mcp_config.example.json`](mcp_config.example.json)):
```json
{
  "mcpServers": {
    "autotunempc": {
      "url": "https://api.autotunempc.com/mcp",
      "transport": "streamable-http"
    }
  }
}
```

See **[autotunempc.com/llms.txt](https://autotunempc.com/llms.txt)** and **[autotunempc.com/.well-known/x402](https://autotunempc.com/.well-known/x402)** for full tool schemas and Bazaar metadata.

---

## Audited Performance Highlights (`v1.5.0` · Engine `70b0d17`)

Every figure below comes from deterministic benchmark JSON/CSV runs audited by SHA-256 hash—full interactive traces, side-by-side videos, and hardware provenance are published at [autotunempc.com/benchmarks](https://autotunempc.com/benchmarks) and [github.com/kaiden8/autotunempc-nav2-bench](https://github.com/kaiden8/autotunempc-nav2-bench).

### 0. `v1.5.0` External ROS 2 Jazzy + Clearpath Jackal Benchmark (400 Gazebo Harmonic Trials, Engine `70b0d17`)

Standalone external benchmark repository: **[github.com/kaiden8/autotunempc-nav2-bench](https://github.com/kaiden8/autotunempc-nav2-bench)** (`environment=SIMULATION`, Clearpath Jackal `0.50 m/s` platform cap, `20 Hz` Nav2 `controller_server`, untouched upstream Nav2 MPPI `B=1000` and RPP baselines).

#### A. 250-Trial Dynamic-Obstacle Suite (`5` moving-cylinder scenarios × `10` seeds × `5` arms, fail-fast on first contact $d_{\text{dyn}} \le 0\text{ m}$)

| Tier | Controller Arm | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{\text{dyn}}$ | Succeeded Time | Min $d_{\text{dyn}}$ | `acados` Mean / p95 / Max | `MINSTEP` | CPU ctrl / trk / tot |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Tier 2** | **`autotunempc_cbf_tracker`** | **44/50 (88.0%, [76.2, 94.4]%)** | **2** | **4** | **`0.7693`** | `21.74 s` | **`0.239 m`** | `1.46 / 2.77 / 12.85 ms` | **`0`** | **`17.5 / 2.0 / 19.5%`** |
| Tier 1 | `autotunempc_scan_only` | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | `0.3111` | `21.41 s` | `0.098 m` | `1.45 / 2.62 / 17.33 ms` | `0` | `17.2 / 0.0 / 17.2%` |
| Tier 1 | Stock Nav2 `mppi` (`B=1000`) | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | `0.2991` | `22.32 s` | `0.089 m` | n/a | n/a | `19.2 / 0.0 / 19.2%` |
| Tier 1 | Stock Nav2 `rpp` | 12/50 (24.0%, [14.3, 37.4]%) | 38 | 0 | `0.2055` | `22.27 s` | `0.069 m` | n/a | n/a | `14.8 / 0.0 / 14.8%` |
| *Tier 3* | *`autotunempc_cbf_gt` (Sim GT Oracle)* | *47/50 (94.0%, [83.8, 97.9]%)* | *0* | *3* | *`0.8247`* | *`21.74 s`* | *`0.247 m`* | *`1.48 / 2.76 / 9.70 ms`* | *`0`* | *`17.8 / 0.0 / 17.8%`* |

#### B. 150-Trial Official 50-World Static BARN Challenge Sweep (`range(0, 300, 6)` × `3` controllers)

| Controller | Success | Collisions | Timeouts | Succeeded Mean / Med | All-Trial Mean / Med | Mean BARN Score | `acados` Mean / p95 / Max | `MINSTEP` | CPU |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Stock Nav2 `rpp`** *(Static Winner)* | **43 / 50 (86.0%)** | **0** | **7** | **`32.48 / 28.89 s`** | **`41.94 / 29.54 s`** | **`0.1603`** | n/a | n/a | **`11.03%`** |
| **AutoTuneMPC (`autotunempc`)** | 42 / 50 (84.0%) | 1 | 7 | `37.21 / 33.61 s` | `45.71 / 34.01 s` | `0.1451` | `1.75 / 3.80 / 13.21 ms` | **`0`** | `13.06%` |
| Stock Nav2 `mppi` (`B=1000`) | 39 / 50 (78.0%) | 0 | 11 | `45.14 / 42.82 s` | `57.21 / 50.19 s` | `0.1163` | n/a | n/a | `16.28%` |

*Honest trade-offs: On dynamic obstacles, `autotunempc_scan_only` (`36.0%`) ties stock `mppi` (`36.0%`), showing that the `+52` percentage-point gain (`88.0%`, paired exact McNemar $p < 0.0001$) comes from the 3-layer stack coupling [`ros2/lidar_obstacle_tracker_cpp/`](ros2/lidar_obstacle_tracker_cpp/) (`2.0%` CPU) with the predictive crossing-yield shaper (`shape_crossing_yield_reference_noalloc`, active for non-Ackermann plants) and Composite-CBF filter at stock-MPPI CPU parity (`19.5%` vs `19.2%`). On static BARN worlds, stock **Nav2 RPP** wins overall completion (`43/50` vs `42/50`) and lowest CPU (`11.03%`), while AutoTuneMPC records `0` `ACADOS_MINSTEP` failures across all 400 trials (`1` static corner-clip collision on BARN World 264 and `4` collision-free occlusion timeouts in `blind_corner_emergence`).*

### Hardware highlights

- **4WD Skid-Steer v1.5 Stack ([`skid_steer_4wd/`](skid_steer_4wd/) · [Sim-to-Real Quickstart](https://autotunempc.com/docs/sim-to-real-quickstart)):** 5-state $C^\infty$ ROC `icr_skid_steer` SysID with 3-way holdout gate (`-53.6%` vs. constant-ICR, `-94.6%` vs. diff-drive), live `alpha_terrain` adaptation via `acados` runtime `p` (`-28.0%` wet-soil RMSE / `-44.0%` max error with DOB, `allocs = 0`), slip- and bump-resilient `skid_steer_odom_node` (`-93.3%` speed RMSE / `-99.3%` yaw-rate RMSE vs. `diff_drive_controller`, `allocs = 0`), and Phase 3 zero-alloc RT jitter ring buffer + `PREEMPT_RT` hooks.
- **Real Hardware Validation — 18 m Loose-Dirt Slalom ([`hardware_validation/`](hardware_validation/) · [Field Video & Telemetry](https://autotunempc.com/benchmarks#hardware-validation)):** Empirical ROS 2 Humble bag audit on a 32-lb 4WD skid-steer rover (`udoo_skid`, static box obstacles on loose dirt): `18.66 m` closed-loop path (`563/563` `/cmd_vel == /cmd_vel_nav`, `0` `/joy` inputs), `3.3 cm` settled goal error (`8.4 cm` at cutoff), `49.4%` measured tire yaw scrubbing (`1.98×` effective ICR track-width factor), and **`2.30 / 6.42 / 11.08 ms`** mean / p95 / max onboard `acados_sqp_rti` solve (`0` fallbacks across `562` ticks @ `20.0 Hz`).
- **Dynamic Pop-Up Obstacle Safety (C++20 Composite-CBF + Clamped ACI):** Under unmapped moving pop-up obstacles, baseline MPC hits `-0.3240 m` min clearance (`23` collision ticks). Enabling Composite-CBF + Clamped ACI cuts collisions to **`0`** (`+0.0545 m` clearance, **`0.681 ms`** mean tick, **`allocs = 0`**), with deterministic Stage-2 slack-QP braking fallback on empty hard intersections. *(Clamped ACI bounds tube padding to prevent deadlocks rather than claiming unbounded asymptotic coverage.)*

<details>
<summary>Secondary benchmark tables (TurtleBot 4, 4WD Headland, SBC, 4 MCUs, Multi-Plant)</summary>

### 1. ROS 2 Nav2 C++20 `acados` SQP-RTI vs. MPPI / DWB / RPP (36 Ignition Gazebo Trials)

<p align="center">
  <img src="assets/hero_benchmark_overview.png" alt="AutoTuneMPC vs Nav2 MPPI, DWB, and RPP — 36 Ignition Gazebo TurtleBot 4 trials" width="100%" />
</p>

Identical TurtleBot 4 robot (`r = 0.175 m`), `20 Hz` loop, `v ∈ [0, 0.46] m/s`, `|ω| ≤ 1.9 rad/s`, `|a_v| ≤ 0.9 m/s²`, `|a_ω| ≤ 3.2 rad/s²`, shared `NavfnPlanner` (`use_astar=true`) and `SimpleGoalChecker` across 3 tasks × 3 seeds each — including a **`0.76 m` narrow doorway**:

| Controller (`nav2_core::Controller`) | Success | Mean Sim Time | Tick Mean / p95 / Max | Mean CPU | Collisions / Recoveries / Exceptions | Heap Allocs |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **AutoTuneMPC (`acados` SQP-RTI C++20)** | **9 / 9** | **`22.94 s`** *(20% faster than MPPI)* | **`1.88 / 3.15 / 10.99 ms`** *(4.2× faster compute)* | **`13.6%`** | **`0 / 0 / 0`** | **`0`** |
| Nav2 MPPI (`B=2000`) | 9 / 9 | `28.80 s` | `8.00 / 12.01 / 20.29 ms` | `25.8%` | `0 / 0 / 0` | dynamic |
| Nav2 DWB | 9 / 9 | `30.72 s` | `5.68 / 7.96 / 16.57 ms` | `21.4%` | `0 / 5 / 4` | dynamic |
| Nav2 RPP | 9 / 9 | `21.56 s` | `0.36 / 0.64 / 2.19 ms` | `10.7%` | `0 / 0 / 0` | — |

*On low-scrub indoor differential-drive (TurtleBot 4), stock **Nav2 RPP** wins both lap time (`21.56 s`) and compute (`0.36 ms`, `10.7%` CPU) with zero calibration, and **Nav2 MPPI** delivers the smoothest angular commands (`0.41 rad/s²` RMS slew) and highest doorway clearance (`0.184 m`).*

### 1b. 4WD Skid-Steer Headland U-Turn & Unmapped Crate Bypass (12 Ignition Gazebo Trials)

High-scrub rectangular 4WD rover (`0.62 m × 0.50 m`), `20 Hz`, `v ∈ [0, 1.0] m/s`, `|ω| ≤ 1.5 rad/s`, `R = 1.25 m` tight headland U-turn + unmapped `0.50 m × 0.50 m` crate in return crop row ([full breakdown & comparison plot](https://autotunempc.com/benchmarks#skid-steer-headland), config templates in [`skid_steer_4wd/`](skid_steer_4wd/)):

| Controller (`nav2_core::Controller`) | Pass | Mean Lap | Headland CTE RMSE / Max | Crop-Row CTE RMSE / Max | Min OBB Clr | Tick Mean / p95 / WCET | Mean CPU | RMS `dv/dt` · `dw/dt` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **AutoTuneMPC (5D ICR `acados`)** | **3 / 3** | **`24.55 s`** | **`3.45 / 7.22 cm`** | `3.75 / 15.16 cm` | **`25.1 cm`** | `2.88 / 5.54 / 8.89 ms` *(allocs = 0)* | `19.3%` | `0.46 / 1.04` |
| Nav2 RPP (stock Humble 1.1.20) | 3 / 3 | `24.62 s` | `13.83 / 27.05 cm` | `6.45 / 24.86 cm` | `21.6 cm` | **`1.23 / 2.77 / 6.06 ms`** | **`15.8%`** | `0.30 / 0.45` |
| Nav2 DWPP (PR #5783 backport) | 3 / 3 | `24.87 s` | `12.42 / 24.02 cm` | `5.76 / 22.11 cm` | `20.7 cm` | `1.28 / 2.87 / 8.33 ms` | `16.1%` | `0.41 / 0.44` |
| Nav2 MPPI (`B=2000`, DiffDrive) | 3 / 3 | `32.84 s` | `7.49 / 15.80 cm` | **`1.54 / 5.43 cm`** | `23.3 cm` | `10.92 / 17.16 / 32.23 ms` | `34.3%` | **`0.18 / 0.41`** |

*Where RPP/DWPP and MPPI win: **Nav2 RPP / DWPP (PR #5783)** stay lightest on CPU (`1.23–1.28 ms` mean, `15.8–16.1%` CPU) with zero SysID calibration, and **Nav2 MPPI** wins straight crop-row tracking (`1.54 cm` RMSE / `5.43 cm` max) and command smoothness (`0.18 m/s²` / `0.41 rad/s²` RMS slew) at `34.3%` CPU and `32.84 s` lap time. **AutoTuneMPC** cuts tight headland CTE RMSE `3.6×–4.0×` vs. DWPP/RPP and `2.2×` vs. MPPI while matching RPP's lap time (`24.55 s`) and holding the largest min OBB clearance (`25.1 cm`) with `0/0/0` collisions/recoveries/exceptions (`allocs = 0`, `0.649 ms` core `acados` solve).*

### 2. Physical Edge-SBC Timing — LattePanda Sigma (Native C++20 `-O3 -Wall -Wextra -Werror`)

Measured directly on **LattePanda Sigma (`13th Gen Intel Core i5-1340P`, Ubuntu 22.04.5 LTS, ROS 2 Humble, `powersave` governor)** running the full exported C++20 `ros2_cpp_package` (`1,000` ticks, `0` CBF collisions across `490` interventions, **`allocs = 0`**):

| Control Loop Rate | Period Budget | Mean / p95 / WCET Latency | WCET Ceiling | Mean Single-Core CPU | WCET Headroom |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **20 Hz** (Nav2 default) | `50.0 ms` | **`0.607 / 1.098 / 1.315 ms`** | **`760.6 Hz`** | **`1.21%`** | **`48.69 ms` (97.4%)** |
| **50 Hz** (fast mobile base) | `20.0 ms` | `0.607 / 1.098 / 1.315 ms` | `760.6 Hz` | `3.03%` | `18.69 ms` (93.4%) |
| **100 Hz** (agile / F1TENTH) | `10.0 ms` | `0.607 / 1.098 / 1.315 ms` | `760.6 Hz` | `6.07%` | `8.69 ms` (86.9%) |

*ARM64 (`aarch64`) source portability (`-O3 -Wall -Wextra -Werror`, zero x86-specific flags, `ctest` + `allocs = 0`) is verified via `aarch64` build & emulation for Raspberry Pi 5 / Jetson Orin targets.*

### 3. Physical Silicon — 4 MCUs Across 3 CPU Architectures (Bit-Identical ANSI C99 Export)

Same verbatim `tinympc_c` solver (`nx=5, nu=2, n_aug=7, N=20, dt=0.05 s, 16 ADMM iters`, `-DTINYMPC_USE_FLOAT=1 -O3 -Wall -Wextra -Werror`, `solver_c_sha256: ee99dc9f…`) compiled and timed on **4 physical microcontrollers** across **ARM, RISC-V, and Xtensa**:

| Physical MCU | CPU ISA & Clock | FPU | Flash (`.text+.rodata`) | Static SRAM | Mean / p95 / WCET | WCET Rate | Meets 20 Hz? | Allocs | x86 `f64` Parity |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **ESP32-S3** | Xtensa LX7 @ `240 MHz` | HW FPU-sp | `6,415 B` | **`1,984 B`** | **`1.05 / 1.05 / 1.21 ms`** | **`824.5 Hz`** | **PASS** | **`0`** | `1.15e-6` |
| **STM32L4S5VIT6** | ARM Cortex-M4F @ `120 MHz` | `fpv4-sp-d16` | `6,844 B` | **`1,984 B`** | **`2.32 / 2.86 / 2.89 ms`** | **`345.8 Hz`** | **PASS** | **`0`** | `1.17e-6` |
| **ESP32-C6** | RISC-V RV32IMAC @ `160 MHz` | None (soft-f32) | `12,388 B` | **`1,984 B`** | `25.72 / 25.91 / 25.96 ms` | `38.5 Hz` | **PASS** | **`0`** | `1.17e-6` |
| **STM32G070RB** | ARM Cortex-M0+ @ `64 MHz` | None (soft-f32) | `8,968 B` | **`1,984 B`** | `175.49 / 176.48 / 177.21 ms` | `5.6 Hz` | No (5 Hz) | **`0`** | `1.17e-6` |

- **STM32L4S5 Live Hardware Proofs (`B-L4S5I-IOT01A`):**
  - **20 Hz Closed-Loop USB-UART HIL (`200` ticks, `10.0 s`):** `0.0471 m` terminal error, `0.1585 m` min clearance, `0` violations, `2.01 ms` mean MCU solve (`2.81e-6 m` parity vs. host `double`).
  - **Live Onboard VL53L0X Laser ToF → `tinympc_obstacle_guard()`:** Real photons (`760 mm -> 39 mm`) cleanly triggered all 3 safety zones (`clear`, `slow/deflect`, `hard stop u0 = 0.0`) at `1.78 ms` WCET, `allocs = 0`.
  - **HW FPU Speedup:** `24.78×` faster (`2.32 ms` vs. `57.47 ms` soft-`double`) on the exact same silicon.

### 4. Multi-Plant & Advanced Tuning Highlights

| Capability | Audited Result |
| :--- | :--- |
| **Omnidirectional / Swerve AMR (`omni_mecanum`)** | 3-DOF holonomic `[x, y, theta, vx, vy, omega]`, C++20/Nav2 export **`0.405 ms`** mean, `allocs = 0` |
| **BlueROV2 4-DOF (`bluerov2_fossen`)** | 6-thruster Fossen DOB-NMPC (`0.12 s` T200 lag, `1 Hz` USBL): **`-13.5%`** KPI & **`-56.4%`** thruster chatter vs. 30-trial Optuna-PID (`2.18 ms` p95) |
| **OOD-Gated Residual Dynamics (C++20)** | Held-out nonlinear slip/drag RMSE `-93.2%` with DOB (`-42.9%` over DOB alone); **`0.119 µs`** isolated C++20 eval (`allocs = 0`, `3.55e-15` parity); cosine-decayed to strictly `0.0` outside training envelope |
| **Differentiable MPC (IFT KKT)** | Analytic KKT gradients verified vs. central finite differences (`rel_err < 1e-4`); up to **4.15×** lower held-out KPI than wall-matched black-box tuning on 28-parameter `bluerov2_fossen` |

</details>

---

## What's Free vs. Paid (Clear Licensing & IP Boundary)

| Tier | What You Get | Access |
| :--- | :--- | :--- |
| **Free Discovery & Verification** | `/try` (69 scenarios), `POST /v1/validate`, `POST /v1/simulate`, `POST /v1/pareto/explore`, `POST /v1/sysid` (linear A/B), `GET /v1/presets/hardware`, `GET /v1/export/preview`, fixed-plant evaluation kits (`/examples` & [`autotunempc-nav2-bench`](https://github.com/kaiden8/autotunempc-nav2-bench), `LICENSE-EVALUATION.txt`), and the Apache-2.0 packages in this repo | Free, no API key |
| **Tier 1 Agent Micro-Utilities** | `POST /v1/solve` (`$0.02`), `POST /v1/safety/cbf-filter` (`$0.02`), `POST /v1/mcu/feasibility` (`$0.02`), `POST /v1/safety/trajectory-audit` (`$0.05`), `POST /v1/sysid/diagnose` (`$0.05`) | `1 solve credit` (`X-API-Key`) or x402 Base USDC |
| **Tier 2 Compute & Tuning** | `POST /v1/sysid/fit` (`$0.25` / **`5 solve credits`**), `POST /v1/sysid/residual-fit` (`$0.50` / **`10 solve credits`**), `POST /v1/verify/sil-gauntlet` (`$0.50` / **`10 solve credits`**), `POST /v1/autotune` (`$1.00` / **`1 autotune credit`**; `3` for `tier3_titan`, job export included) | Pack credits (`X-API-Key`) or x402 Base USDC |
| **Tier 3 Indie R&D & Commercial Codegen Exports** | Custom-plant zero-DRM C++20 `nav2_core::Controller` (`ros2_cpp_package`, with Composite-CBF + Clamped ACI + crossing-yield shaper + online terrain adaptation + OOD residuals), `tinympc_c`, `tinympc_micropython`, `acados_python`, `ros2_package` | **`$15` Indie Pack** (`250` solve + `10` autotune credits) or **`$1.50` x402** → `LICENSE-INDIE-RD.txt` (non-commercial single-robot R&D); **`$499` Commercial License** (`5,000` solve + `100` autotune credits) → `LICENSE-COMMERCIAL.txt` (commercial fleets) |
| **Concierge / First-Robot Setup** | Send a 60-second `.db3`/`.mcap` rosbag + URDF limits; receive a tuned, compiled C++20 Nav2 plugin or MCU solver + SIL report | Contact [support@autotunempc.com](mailto:support@autotunempc.com) |

---

## Runnable Scripts in This Repository

All scripts use Python's standard library only (zero extra pip dependencies):

```bash
# Free (no API key needed):
python3 validate.py                                    # POST /v1/validate
python3 sysid_example.py                               # POST /v1/sysid (discrete A/B fit)
python3 export_controller.py --target ros2_cpp_package --preview  # GET /v1/export/preview

# Paid (set AUTOTUNE_API_KEY from https://autotunempc.com/#pricing, or AUTOTUNE_PAYMENT_SIGNATURE for x402):
export AUTOTUNE_API_KEY="your_pack_key"
python3 safety_cbf_filter_example.py                   # POST /v1/safety/cbf-filter ($0.02 / 1 solve credit)
python3 mcu_feasibility_example.py --mcu esp32s3       # POST /v1/mcu/feasibility ($0.02 / 1 solve credit)
python3 export_controller.py --target ros2_cpp_package --out ./out
python3 export_controller.py --target tinympc_c --out ./out
python3 differential_drive.py                          # POST /v1/templates/autotune
python3 battery_peak_shaving.py                        # POST /v1/templates/autotune
python3 root_zone_irrigation.py                        # POST /v1/templates/autotune
```

---

## Apache-2.0 C++ IMM LiDAR Dynamic-Obstacle Tracker (`ros2/lidar_obstacle_tracker_cpp/`)

C++ ROS 2 node (~`2.0%` CPU on Jazzy/Humble) that clusters `/scan` (`sensor_msgs/LaserScan`) with Dietmayer adaptive thresholds, applies the full 3D LiDAR roll TF, merges leg pairs, and runs an IMM Kalman tracker. Published movers use CV-mode velocity capped at `2.4 m/s` and are emitted as `sensor_msgs/PointCloud2` (`x, y, z, vx, vy, radius`) for `autotunempc::MpcNav2Controller`. `/scan_static` masks those moving rays for the Nav2 `global_costmap`:

```bash
# Build inside any ROS 2 Humble / Jazzy colcon workspace:
mkdir -p ~/tracker_ws/src && cp -a ros2/lidar_obstacle_tracker_cpp ~/tracker_ws/src/
cd ~/tracker_ws && colcon build --packages-select lidar_obstacle_tracker_cpp --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# Launch against live or simulated /scan (remapping output topic as needed):
ros2 run lidar_obstacle_tracker_cpp lidar_obstacle_tracker_node \
  --ros-args -p scan_topic:=/scan -p tracks_topic:=/dynamic_obstacles/tracks -p target_frame:=odom
```

---

## Apache-2.0 ROS 2 Unicycle Reference Package (`ros2/autotunempc_sample/`)

Reproduce the 9-scenario ROS 2 Humble safe-corridor NMPC + disturbance observer (`d_hat`) + 20-test offline SIL/WCET suite locally in Docker in ~2 minutes (licensed **Apache-2.0**):

```bash
docker build -f ros2/Dockerfile -t autotunempc-ros2:humble .

# Headless smoke tests + 9/9 scenarios (straight, 90 deg turn, obstacle avoid, blocked goal, 3-obs slalom, popup replan, 180 U-turn, 25% slip, 0.15 m/s drag):
docker compose run --rm ros2-humble

# Compiled C-oracle SQP-RTI (9/9 scenarios, 2.60 ms mean inside Docker):
docker run --rm autotunempc-ros2:humble bash -ec '
  python3 /ws/sim/fake_sim.py &
  SIM_PID=$!
  ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=false solver_backend:=sqp_rti codegen:=true &
  LAUNCH_PID=$!
  sleep 4
  set +e
  python3 /ws/sim/verify_controller.py
  STATUS=$?
  kill $LAUNCH_PID $SIM_PID 2>/dev/null || true
  exit $STATUS
'
```

### Live RViz2 Demo (Full-Bleed 60 FPS Studio Layout)

**Terminal 1 — Launch simulator, planner, safe-corridor MPC node, and RViz2:**
```bash
xhost +local:docker
docker run --rm -it --net=host --name autotunempc-demo \
  -e DISPLAY="$DISPLAY" -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  autotunempc-ros2:humble bash -c \
  "python3 /ws/sim/fake_sim.py & exec ros2 launch autotunempc_sample mpc_controller.launch.py rviz:=true solver_backend:=ipopt"
```

**Terminal 2 — Drive all 9 scenarios in demo pacing mode (`--demo`):**
```bash
docker exec -it autotunempc-demo bash -c \
  "source /opt/ros/humble/setup.bash && [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; python3 /ws/sim/verify_controller.py --demo"
```

*(Full per-scenario tables for `ros2/autotunempc_sample/` are in [`ros2/autotunempc_sample/README.md`](ros2/autotunempc_sample/README.md) and [`ros2/autotunempc_sample/ROBUSTNESS_REPORT.md`](ros2/autotunempc_sample/ROBUSTNESS_REPORT.md).)*

---

## Safety Notice & License

- **Safety:** AutoTuneMPC is an offline tuning, simulation, and code-generation tool. A remote API is never a hardware safety loop. Exported code is provided AS-IS without warranty ([autotunempc.com/terms](https://autotunempc.com/terms)); physical robot deployment requires independent hardware E-stops, actuator limits, and wheels-off-ground HIL verification.
- **License:** This public examples repository (`ros2/autotunempc_sample/`, `ros2/lidar_obstacle_tracker_cpp/`, `tools/rosbag_to_sysid_csv.py`, `skid_steer_4wd/`, and all root client scripts) is licensed under the **Apache License 2.0** (see [LICENSE](LICENSE)). Fixed-plant evaluation kits downloaded from `/examples` and the fixed-plant Jackal benchmark artifact in [`autotunempc-nav2-bench`](https://github.com/kaiden8/autotunempc-nav2-bench) carry `LICENSE-EVALUATION.txt` (non-commercial bench verification & benchmark reproduction only); `$15` Indie Pack and `$1.50` x402 exports bundle `LICENSE-INDIE-RD.txt` (non-commercial single-robot R&D); `$499` Commercial License exports bundle `LICENSE-COMMERCIAL.txt` (commercial multi-robot fleets).
