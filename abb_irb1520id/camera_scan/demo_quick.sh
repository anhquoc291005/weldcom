#!/usr/bin/env bash
# DEMO NHANH: 2 vòng bán cầu (alpha 15° và 30°, R = 328 mm, 10 + 18 = 28 điểm), look-at tâm mặt bàn O.
# MoveIt (IK + Pilz/OMPL + TOTG) -> move_group -> FollowJointTrajectory -> joint_trajectory_controller
# -> abb_mujoco_hardware (mj_step) -> /joint_states. Dừng tại mỗi điểm chụp (camera giả lập bằng timer).
#
#   bash abb_irb1520id/camera_scan/demo_quick.sh            # mở MuJoCo viewer (gương /joint_states) + RViz
#   bash abb_irb1520id/camera_scan/demo_quick.sh --headless # không mở cửa sổ
#   bash abb_irb1520id/camera_scan/demo_quick.sh --rings "[45, 60]"   # đổi vòng
set -eo pipefail
SCAN="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$(dirname "$SCAN")")"
PY="${MUJOCO_ROS_PYTHON:-$ROOT/.venv-ros-mujoco/bin/python}"
rings="[15, 30]"; headless=false; keep=true
while [[ $# -gt 0 ]]; do
  case "$1" in
    --rings) rings="$2"; shift 2 ;;
    --headless) headless=true; keep=false; shift ;;
    --no-keep-open) keep=false; shift ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MPLBACKEND=Agg

# 1) Lập kế hoạch nhanh: ít roll, không dò pha (vài chục giây)
out=$(bash "$SCAN/run_scan.sh" --plan-only --set run.name=demo_quick --set "hemisphere.polar_angles_deg=$rings" \
      --set "camera_orientation.roll_candidates_deg=[0, 90, -90, 180]" --set "hemisphere.phase_search_fractions=[0.0]" \
      2>&1 | tee /dev/stderr | grep '^RUN ' | tail -1)
run_dir="${out#RUN }"
[[ -d "$run_dir" ]] || { echo "lập kế hoạch thất bại" >&2; exit 1; }

# 2) Ngăn xếp ROS 2: ros2_control + MuJoCo hardware + move_group (+ RViz)
export AMENT_PREFIX_PATH="$SCAN/build/install:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$SCAN/build/install/lib:$LD_LIBRARY_PATH"
rviz=true; [[ "$headless" == true ]] && rviz=false
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; sleep 2
  # ros2 launch children (controller_manager, move_group, ...) and the viewer of THIS run only
  pkill -INT -f "$run_dir/generated" 2>/dev/null || true; pkill -f "view_joint_states.py $run_dir" 2>/dev/null || true; sleep 1
  pkill -9 -f "$run_dir/generated" 2>/dev/null || true; pkill -f abb_scan_robot_state_publisher 2>/dev/null || true
  for p in "${pids[@]}"; do kill -9 "$p" 2>/dev/null || true; done; wait 2>/dev/null || true
}
trap cleanup EXIT
ros2 launch "$SCAN/ros2/launch/scan_sim.launch.py" gen_dir:="$run_dir/generated" rviz:=$rviz > "$run_dir/ros_launch.log" 2>&1 & pids+=($!)
"$PY" "$SCAN/scan_markers.py" "$run_dir" > "$run_dir/markers.log" 2>&1 & pids+=($!)
if [[ "$headless" == false ]]; then
  "$PY" "$SCAN/view_joint_states.py" "$run_dir" > "$run_dir/viewer.log" 2>&1 & pids+=($!)
  sleep 3
fi

# 3) Chạy quỹ đạo qua ROS 2, dừng-chụp tại từng điểm
status=0
"$PY" "$SCAN/execute_scan.py" "$run_dir" --mode moveit --timeout 60 2>&1 | grep -v matplotlibrc | tee "$run_dir/execution.log" || true
status=${PIPESTATUS[0]}
echo "KẾT QUẢ: $run_dir (summary.json, capture_events.csv, overview.png, trajectory_report.png)"
if [[ "$keep" == true ]]; then echo "Robot giữ tư thế home. Ctrl+C để đóng demo."; wait "${pids[0]}"; fi
exit $status
