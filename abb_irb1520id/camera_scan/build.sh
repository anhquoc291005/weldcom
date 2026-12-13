#!/usr/bin/env bash
# Build the MoveIt batch tool and the ros2_control MuJoCo hardware plugin (no colcon/sudo needed).
set -eo pipefail
SCAN="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(dirname "$(dirname "$SCAN")")"
PY="${MUJOCO_ROS_PYTHON:-$ROOT/.venv-ros-mujoco/bin/python}"
source /opt/ros/jazzy/setup.bash
IGN="-DCMAKE_IGNORE_PREFIX_PATH=${CONDA_PREFIX:-$HOME/miniforge3}"
mkdir -p "$SCAN/build"
if [[ ! -x "$SCAN/build/tools/camera_moveit_tool" || "$SCAN/cpp/camera_moveit_tool.cpp" -nt "$SCAN/build/tools/camera_moveit_tool" ]]; then
  cmake -S "$SCAN/cpp" -B "$SCAN/build/tools" -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3 "$IGN" > "$SCAN/build/tools.log" 2>&1
  cmake --build "$SCAN/build/tools" -j4 >> "$SCAN/build/tools.log" 2>&1 || { tail -30 "$SCAN/build/tools.log"; exit 1; }
fi
HW="$SCAN/ros2/abb_mujoco_hardware"
if [[ ! -f "$SCAN/build/install/lib/libabb_mujoco_hardware.so" || "$HW/src/mujoco_system.cpp" -nt "$SCAN/build/install/lib/libabb_mujoco_hardware.so" ]]; then
  MJ=$("$PY" -c "import mujoco,os;print(os.path.dirname(mujoco.__file__))")
  cmake -S "$HW" -B "$SCAN/build/hw" -DCMAKE_BUILD_TYPE=Release -DMUJOCO_DIR="$MJ" -DCMAKE_INSTALL_PREFIX="$SCAN/build/install" \
    -DPython3_EXECUTABLE=/usr/bin/python3 "$IGN" > "$SCAN/build/hw.log" 2>&1
  { cmake --build "$SCAN/build/hw" -j4 && cmake --install "$SCAN/build/hw"; } >> "$SCAN/build/hw.log" 2>&1 || { tail -30 "$SCAN/build/hw.log"; exit 1; }
fi
