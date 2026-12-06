#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
export MUJOCO_PYTHON="${MUJOCO_PYTHON:-$PWD/.venv-ros-mujoco/bin/python}"
if [[ ! -s rokae_sr5/trajectory/v_path/results/trajectory.csv ]]; then
  bash rokae_sr5/trajectory/v_path/run.sh
fi
exec bash rokae_sr5/simulation/mujoco/run.sh "$@"
