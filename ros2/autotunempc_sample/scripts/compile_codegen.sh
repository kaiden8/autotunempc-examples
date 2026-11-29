#!/usr/bin/env bash
# Compile the CasADi NLP oracle with gcc. No acados and no extra CMake toolchain.
# Status goes to stderr. A second run reuses the existing .so unless --force.
set -euo pipefail
FORCE=0
if [[ "${1:-}" == "--force" ]]; then
  FORCE=1
fi
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
CACHE="${MPC_RT_CACHE:-/tmp/autotunempc_rt_cache}"
if [[ "$FORCE" -eq 0 ]] && compgen -G "${CACHE}/rt_oracle_*.so" > /dev/null; then
  echo "codegen: oracle already built in ${CACHE}" >&2
  exit 0
fi
export PYTHONPATH="${ROOT}${PYTHONPATH:+:$PYTHONPATH}"
python3 - << 'PY'
import sys

sys.stdout = sys.stderr

from autotunempc_sample.exported_plant import PLANT
from autotunempc_sample.mpc_node import build_f_disc
from autotunempc_sample.rt_solver import RealTimeSolver

plant = PLANT(build_f_disc())
solver = RealTimeSolver(
    plant,
    horizon=min(12, int(plant.horizon)),
    backend="sqp_rti",
    codegen=True,
)
print(solver.library_path, file=sys.stderr)
PY
