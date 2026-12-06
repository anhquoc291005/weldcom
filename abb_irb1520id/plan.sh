#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
mkdir -p results generated
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
/usr/bin/python3 prepare.py
mkdir -p results
printf '{"success": false, "status": "planning in progress or failed"}\n' > results/summary.json
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_IGNORE_PREFIX_PATH="${CONDA_PREFIX:-/home/anhquoc2910/miniforge3}" > results/build.log 2>&1
cmake --build build -j2 >> results/build.log 2>&1
./build/abb_plan --ros-args --params-file generated/params.yaml --params-file generated/scene_params.yaml 2>&1 | tee results/planning.log
../.venv-ros-mujoco/bin/python analyze.py
../.venv-ros-mujoco/bin/python build_model.py
