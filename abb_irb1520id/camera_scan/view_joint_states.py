#!/usr/bin/env python3
"""MuJoCo viewer that MIRRORS the measured /joint_states of the ros2_control simulation (display only).

Physics runs inside abb_mujoco_hardware (controller_manager); this window only copies the measured joint
angles into a separate MjData for drawing. Candidate capture points are drawn with their planned status.

    python abb_irb1520id/camera_scan/view_joint_states.py <run_dir>
"""
import csv
import sys
import threading
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parent))
from abbscan.report import STATUS_COLORS  # noqa: E402

NAMES = [f'joint_{i}' for i in range(1, 7)]


def rgba(h):
    h = h.lstrip('#')
    return np.array([int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)] + [1.0], np.float32)


def main():
    run = Path(sys.argv[1])
    m = mujoco.MjModel.from_xml_path(str(run / 'generated/abb_camera_scene.xml'))
    d = mujoco.MjData(m)
    pts = [([float(r['x_m']), float(r['y_m']), float(r['z_m'])], rgba(STATUS_COLORS.get(r['status'], '#ff00ff')))
           for r in csv.DictReader(open(run / 'candidate_views.csv')) if r['selected_phase_set'] == 'True']
    lock = threading.Lock()
    q = {'v': None}
    rclpy.init()
    node = Node('abb_camera_scan_mirror_viewer')

    def cb(msg):
        if set(NAMES) <= set(msg.name):
            with lock:
                q['v'] = [msg.position[msg.name.index(n)] for n in NAMES]
    node.create_subscription(JointState, '/joint_states', cb, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    trail = []
    with mujoco.viewer.launch_passive(m, d) as v:
        v.cam.lookat[:] = [0.75, 0, 0.75]
        v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.0, 210, -22
        while v.is_running():
            with lock:
                if q['v'] is not None:
                    d.qpos[:] = q['v']
            mujoco.mj_kinematics(m, d)
            p = d.site('camera_optical').xpos.copy()
            if not trail or np.linalg.norm(p - trail[-1]) > 0.005:
                trail = (trail + [p])[-600:]
            with v.lock():
                v.user_scn.ngeom = 0
                for pos, col in pts:
                    _add(v.user_scn, pos, 0.007, col)
                for t in trail:
                    _add(v.user_scn, t, 0.0025, np.array([0.1, 0.3, 0.9, 1], np.float32))
            v.sync()
            import time
            time.sleep(0.02)
    rclpy.try_shutdown()


def _add(scn, p, r, c):
    if scn.ngeom < scn.maxgeom:
        mujoco.mjv_initGeom(scn.geoms[scn.ngeom], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([r, r, r]),
                            np.asarray(p, float), np.eye(3).flatten(), c)
        scn.ngeom += 1


if __name__ == '__main__':
    main()
