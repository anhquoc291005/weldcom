"""Run the compiled MoveIt 2 batch tool (camera_moveit_tool) on JSON requests."""
from __future__ import annotations

import json
import os
import subprocess
import tempfile
from pathlib import Path

import yaml

from .config import ABB_ROOT, SCAN_ROOT, boxes

TOOL = SCAN_ROOT / 'build/tools/camera_moveit_tool'


def ros_env():
    env = dict(os.environ)
    if 'AMENT_PREFIX_PATH' not in env:
        out = subprocess.run(['bash', '-c', 'source /opt/ros/jazzy/setup.bash && env -0'], capture_output=True, check=True)
        env = dict(item.split('=', 1) for item in out.stdout.decode().split('\0') if '=' in item)
    env.setdefault('ROS_DOMAIN_ID', '91')
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env['RCUTILS_LOGGING_SEVERITY'] = env.get('RCUTILS_LOGGING_SEVERITY', 'WARN')
    return env


def build_tool(log=None):
    env = ros_env()
    cmd = (f'cmake -S {SCAN_ROOT/"cpp"} -B {SCAN_ROOT/"build/tools"} -DCMAKE_BUILD_TYPE=Release '
           f'-DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_IGNORE_PREFIX_PATH="${{CONDA_PREFIX:-$HOME/miniforge3}}" '
           f'&& cmake --build {SCAN_ROOT/"build/tools"} -j4')
    r = subprocess.run(['bash', '-c', cmd], env=env, capture_output=True, text=True)
    if log:
        Path(log).write_text(r.stdout + r.stderr)
    if r.returncode:
        raise RuntimeError('building camera_moveit_tool failed:\n' + r.stderr[-3000:])


def scene_boxes(cfg, extra=()):
    out = [{'name': n, 'T_world_box': T.tolist(), 'size_m': s.tolist()} for n, T, s in boxes(cfg)]
    return out + list(extra)


def run(cfg, request: dict, gen_dir: Path, log_path: Path | None = None, extra_boxes=()):
    if not TOOL.exists():
        build_tool()
    req = {'group': cfg['robot']['group'], 'tip': cfg['robot']['camera_link'],
           'jacobian_L_m': cfg['feasibility']['jacobian_L_m'], 'boxes': scene_boxes(cfg, extra_boxes), **request}
    with tempfile.TemporaryDirectory() as tmp:
        rq, rs = Path(tmp) / 'req.json', Path(tmp) / 'res.json'
        rq.write_text(json.dumps(req))
        cmd = [str(TOOL), '--ros-args', '--params-file', str(gen_dir / 'moveit_params.yaml'),
               '-p', f'request:={rq}', '-p', f'response:={rs}', '--log-level', 'warn']
        r = subprocess.run(cmd, env=ros_env(), capture_output=True, text=True)
        if log_path:
            with open(log_path, 'a') as f:
                f.write(f'$ {" ".join(cmd[:1])} mode={request.get("mode")}\n{r.stdout}{r.stderr}\n')
        if r.returncode or not rs.exists():
            raise RuntimeError(f'camera_moveit_tool failed ({r.returncode}):\n{r.stderr[-3000:]}')
        return json.loads(rs.read_text())


def limits(cfg):
    jl = yaml.safe_load((ABB_ROOT / cfg['robot']['joint_limits_file']).read_text())['joint_limits']
    return {k: {'max_velocity': float(v['max_velocity']), 'max_acceleration': float(v['max_acceleration'])} for k, v in jl.items()}


def transition_request(cfg, segments):
    m = cfg['motion']
    f = cfg['feasibility']
    return {'mode': 'transitions', 'planners': m['planners'], 'segments': segments,
            'velocity_scaling': m['velocity_scaling'], 'acceleration_scaling': m['acceleration_scaling'],
            'ompl_time_s': m['ompl_time_s'], 'ompl_attempts': m['ompl_attempts'],
            'resample_dt_s': m['totg_resample_dt_s'], 'time_parameterization': m['time_parameterization'],
            'max_joint_step_rad': m['validation_max_joint_step_rad'], 'limits': limits(cfg),
            'sigma_reject': f['sigma_reject'], 'clearance_reject_m': f['clearance_reject_m']}
