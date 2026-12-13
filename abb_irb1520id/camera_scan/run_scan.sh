#!/usr/bin/env bash
# Plan (stages A-D) and execute (stage E) the ABB IRB1520ID hemisphere camera scan, headless.
#
#   bash abb_irb1520id/camera_scan/run_scan.sh [--config FILE] [--set key=value]... \
#        [--mode moveit|direct] [--rviz] [--plan-only] [--run-dir EXISTING_RUN]
#
# Execution path: MoveIt plan -> move_group /execute_trajectory -> FollowJointTrajectory ->
# joint_trajectory_controller -> abb_mujoco_hardware (mj_step) -> /joint_states (measured).
set -eo pipefail
SCAN="$(cd "$(dirname "$0")" && pwd)"
ABB="$(dirname "$SCAN")"
ROOT="$(dirname "$ABB")"
PY="${MUJOCO_ROS_PYTHON:-$ROOT/.venv-ros-mujoco/bin/python}"
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export MPLBACKEND=Agg

config="$SCAN/config/scan_r328.yaml"; sets=(); mode=moveit; rviz=false; plan_only=false; run_dir=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --config) config="$2"; shift 2 ;;
    --set) sets+=(--set "$2"); shift 2 ;;
    --mode) mode="$2"; shift 2 ;;
    --rviz) rviz=true; shift ;;
    --plan-only) plan_only=true; shift ;;
    --run-dir) run_dir="$2"; shift 2 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done

bash "$SCAN/build.sh"
[[ -s "$ABB/generated/abb_torch.urdf" ]] || /usr/bin/python3 "$ABB/prepare.py"

if [[ -z "$run_dir" ]]; then
  out=$("$PY" "$SCAN/plan_scan.py" --config "$config" "${sets[@]}" 2>&1 | grep -v matplotlibrc | tee /dev/stderr | grep '^OUTPUT ' | tail -1)
  run_dir="${out#OUTPUT }"
  [[ -d "$run_dir" ]] || { echo "planning produced no run directory" >&2; exit 1; }
  grep -q '"status": "planned"' "$run_dir/summary.json" || { echo "planning failed, see $run_dir/summary.json" >&2; exit 1; }
fi
echo "RUN $run_dir"
[[ "$plan_only" == true ]] && exit 0
[[ -s "$run_dir/plan_segments.json" ]] || { echo "no plan_segments.json in $run_dir" >&2; exit 1; }

export AMENT_PREFIX_PATH="$SCAN/build/install:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$SCAN/build/install/lib:$LD_LIBRARY_PATH"
rm -f "$run_dir/generated/hardware_report.json"
ros2 launch "$SCAN/ros2/launch/scan_sim.launch.py" gen_dir:="$run_dir/generated" rviz:=$rviz > "$run_dir/ros_launch.log" 2>&1 &
launch_pid=$!
cleanup() {
  kill -INT "$launch_pid" 2>/dev/null || true
  for _ in $(seq 50); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.2; done
  kill -TERM "$launch_pid" 2>/dev/null || true
  pkill -INT -f "$run_dir/generated" 2>/dev/null || true; sleep 1; pkill -9 -f "$run_dir/generated" 2>/dev/null || true; pkill -f abb_scan_robot_state_publisher 2>/dev/null || true
  wait "$launch_pid" 2>/dev/null || true
}
trap cleanup EXIT
status=0
"$PY" "$SCAN/execute_scan.py" "$run_dir" --mode "$mode" --timeout 60 2>&1 | grep -v matplotlibrc | tee "$run_dir/execution.log" || status=$?
status=${PIPESTATUS[0]}
cleanup
trap - EXIT
"$PY" "$SCAN/execute_scan.py" "$run_dir" --finalize-only --hw-report "$run_dir/generated/hardware_report.json" 2>&1 | grep -v matplotlibrc || status=1
echo "RUN $run_dir"
exit $status
