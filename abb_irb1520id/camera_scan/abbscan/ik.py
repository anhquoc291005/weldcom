"""Analytic (semi-analytic) IK seeds at the camera optical frame, using kinematics/model.py.

The arm model (ABB joint signs, J5 -90..+135 deg) is shared with the welding demo; only the
tool adapter changes: T_link6_optical = T_link6_flange * T_flange_camera.
"""
from __future__ import annotations

import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from .config import ABB_ROOT, T_flange_camera

sys.path.insert(0, str(ABB_ROOT / 'kinematics'))
from model import Robot  # noqa: E402

_ROBOT = None


def camera_robot(cfg=None, T_fc=None):
    r = Robot()
    r.adapter = r.flange @ (T_fc if T_fc is not None else T_flange_camera(cfg))
    return r


def _init(T_fc):
    global _ROBOT
    _ROBOT = camera_robot(T_fc=T_fc)


def _solve(args):
    T, samples = args
    try:
        return [q.tolist() for q in _ROBOT.ik_semi_analytic(T, samples=samples)]
    except ValueError:
        return []


def analytic_solutions(cfg, poses, samples=180, workers=None):
    """poses: list of 4x4 T_base_optical. Returns list of lists of q (rad)."""
    T_fc = T_flange_camera(cfg)
    with ProcessPoolExecutor(max_workers=workers, initializer=_init, initargs=(T_fc,)) as ex:
        return list(ex.map(_solve, [(np.asarray(T), samples) for T in poses], chunksize=8))


def fk(cfg, q):
    return camera_robot(cfg).fk(np.asarray(q, float))
