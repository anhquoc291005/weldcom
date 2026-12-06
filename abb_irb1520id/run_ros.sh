#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python_bin="${MUJOCO_ROS_PYTHON:-$PWD/../.venv-ros-mujoco/bin/python}"
replan=false
rviz=false
keep_open=false
server_args=()
for arg in "$@"; do
  case "$arg" in
    --replan) replan=true ;;
    --rviz) rviz=true ;;
    --keep-open) keep_open=true ;;
    *) server_args+=("$arg") ;;
  esac
done
if [[ "$replan" == true || ! -s results/trajectory.csv ]]; then
  bash plan.sh
fi
"$python_bin" build_model.py
pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
if [[ "$rviz" == true ]]; then
  ros2 launch "$PWD/display.launch.py" > results/rviz.log 2>&1 &
  pids+=("$!")
fi
"$python_bin" ros_trajectory.py serve "${server_args[@]}" > >(tee results/ros_server.log) 2>&1 &
server_pid=$!; pids+=("$server_pid")
"$python_bin" ros_trajectory.py send > >(tee results/ros_client.log) 2>&1 &
client_pid=$!; pids+=("$client_pid")
status=0
wait -n -p finished "$server_pid" "$client_pid" || status=$?
if [[ "$finished" == "$server_pid" ]]; then
  echo 'MuJoCo server stopped before execution finished.' >&2
  exit 1
fi
if [[ "$status" == 0 && "$keep_open" == true ]]; then
  echo 'Trajectory completed. Holding final pose; Ctrl+C closes the demo.'
  wait "$server_pid"
fi
exit "$status"
