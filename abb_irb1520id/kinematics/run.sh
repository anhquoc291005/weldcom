#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
python_bin="${MUJOCO_PYTHON:-$PWD/../.venv-ros-mujoco/bin/python}"
if [[ "${1:-}" == --replan || ! -s results/trajectory.csv ]]; then
  bash plan.sh
fi
bash run.sh
"$python_bin" kinematics/validate.py
MUJOCO_GL="${MUJOCO_GL:-egl}" "$python_bin" kinematics/render_motion.py
report_python="${REPORT_PYTHON:-$python_bin}"
if "$report_python" -c 'import reportlab' >/dev/null 2>&1; then
  "$report_python" kinematics/export_report.py
else
  echo 'PDF: install kinematics/requirements-report.txt or set REPORT_PYTHON, then run kinematics/export_report.py.'
fi
echo 'FK, IK, physics, CSV, plots and GIF: abb_irb1520id/results/kinematics'
