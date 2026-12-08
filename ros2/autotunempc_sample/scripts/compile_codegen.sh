#!/usr/bin/env bash
# Compile the CasADi NLP oracle with gcc. No acados and no extra CMake toolchain.
# Status goes to stderr. A second run reuses the exact signature .so unless --force.
set -euo pipefail
FORCE=0
if [[ "${1:-}" == "--force" ]]; then
  FORCE=1
fi
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
export PYTHONPATH="${ROOT}${PYTHONPATH:+:$PYTHONPATH}"
export AUTOTUNE_FORCE_CODEGEN="${FORCE}"
python3 - << 'PY'
import os
import sys
from pathlib import Path

sys.stdout = sys.stderr

from autotunempc_sample.exported_plant import PLANT
from autotunempc_sample.mpc_node import N_SAFE, Q, Qf, R, Rd, SAFE_CORRIDORS, build_f_disc
from autotunempc_sample.rt_solver import RealTimeSolver

force = os.environ.get("AUTOTUNE_FORCE_CODEGEN") == "1"
plant = PLANT(build_f_disc())
horizon_rt = min(12, int(plant.horizon))
n_half = int(N_SAFE) if SAFE_CORRIDORS else None
cache = Path(os.environ.get("MPC_RT_CACHE", "/tmp/autotunempc_rt_cache"))
cache.mkdir(parents=True, exist_ok=True)
sig = RealTimeSolver.signature_for(
    plant,
    horizon_rt,
    n_half=n_half,
    stage_weight=Q,
    input_weight=R,
    slew_weight=Rd,
    terminal_weight=Qf,
)
expected = cache / f"rt_oracle_{sig}.so"
expected_sqp = cache / f"rt_sqp_{sig}.so"
if expected.exists() and not force:
    print(f"codegen: oracle already built at {expected}", file=sys.stderr)
    sys.exit(0)
if force:
    for candidate in (expected, expected_sqp):
        if candidate.exists():
            candidate.unlink()

solver = RealTimeSolver(
    plant,
    horizon=horizon_rt,
    backend="sqp_rti",
    codegen=True,
    stage_weight=Q,
    input_weight=R,
    slew_weight=Rd,
    terminal_weight=Qf,
    n_half=n_half,
)
print(solver.library_path, file=sys.stderr)
PY
