#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
python_bin="${MUJOCO_PYTHON:-$PWD/../.venv-ros-mujoco/bin/python}"
if [[ "${1:-}" == --replan || ! -s results/trajectory.csv ]]; then
  if [[ "${1:-}" == --replan ]]; then shift; fi
  bash plan.sh
fi
"$python_bin" build_model.py
exec "$python_bin" simulate.py "$@"
