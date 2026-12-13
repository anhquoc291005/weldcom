"""Section 11: geometry, parameters, frames, orientation."""
import copy
import math

import numpy as np
import pytest

from abbscan import config as C, geometry as G


def test_default_counts(cfg):
    rings = G.rings(cfg)
    assert [r.n_points for r in rings] == [10, 18, 26, 30, 34]
    assert len(G.candidates(cfg)) == 118
    assert all(r.n_points % 2 == 0 for r in rings)


def test_points_on_sphere_rings_and_arc_step(cfg):
    O, u, v, n = C.table_frame(cfg)
    R = cfg['hemisphere']['radius_m']
    s_max = cfg['hemisphere']['max_arc_step_m']
    assert np.allclose(O, [0.88, 0.0, 0.63])              # top face of the table, not the plate centre
    cands = G.candidates(cfg)
    for ring in G.rings(cfg):
        pts = np.array([c.position for c in cands if c.ring == ring.index])
        assert np.allclose(np.linalg.norm(pts - O, axis=1), R, atol=1e-12)
        assert np.allclose((pts - O) @ n, ring.height, atol=1e-12)          # same h on a ring
        assert np.allclose(np.linalg.norm(pts - ring.center, axis=1), ring.radius, atol=1e-12)
        chord = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]), axis=0), axis=1)
        assert ring.arc_step <= s_max + 1e-12 and chord.max() <= s_max + 1e-12
        # alpha is the angle between n and OP (not between CP and n)
        ang = np.degrees(np.arccos(((pts - O) @ n) / R))
        assert np.allclose(ang, math.degrees(ring.alpha))


def test_ceil_roundoff_guard():
    s = 0.06
    r = 3 * s / math.pi                     # pi*r/s == 3 exactly (up to float error)
    assert G.points_on_ring(r, s, 4) == 6
    assert G.points_on_ring(r * (1 + 1e-6), s, 4) == 8


def test_radius_and_step_monotonic(cfg):
    prev = None
    for R in [0.2, 0.25, 0.328, 0.4, 0.5, 0.6]:
        c = copy.deepcopy(cfg)
        c['hemisphere']['radius_m'] = R
        n = [r.n_points for r in G.rings(c)]
        if prev:
            assert all(a >= b for a, b in zip(n, prev))
        prev = n
    c = copy.deepcopy(cfg)
    c['hemisphere']['max_arc_step_m'] = 0.03
    assert sum(r.n_points for r in G.rings(c)) > 118


@pytest.mark.parametrize('key,value', [('hemisphere.radius_m', '-0.3'), ('hemisphere.radius_m', '0'),
                                       ('hemisphere.polar_angles_deg', '[0, 30]'), ('hemisphere.polar_angles_deg', '[30, 95]'),
                                       ('hemisphere.min_points_per_ring', '5'), ('hemisphere.max_arc_step_m', '-1'),
                                       ('hemisphere.polar_angles_deg', '[30, 30]'),
                                       ('scene.table.size_m', '[0.6, -0.5, 0.1]'),
                                       ('camera_orientation.look_at', 'somewhere')])
def test_invalid_inputs(cfg, key, value):
    with pytest.raises(C.ConfigError):
        C.override(cfg, key, value)


def test_invalid_normal_rejected(cfg):
    c = copy.deepcopy(cfg)
    c['scene']['table']['rpy_rad'] = [float('nan'), 0, 0]
    with pytest.raises(C.ConfigError):
        C.validate(c)


def test_table_translation_and_rotation(cfg):
    c = copy.deepcopy(cfg)
    c['scene']['table']['center_m'] = [0.9, 0.1, 0.5]
    c['scene']['table']['rpy_rad'] = [math.radians(10), math.radians(-5), math.radians(30)]
    O, u, v, n = C.table_frame(c)
    Rt = C.rpy_matrix(c['scene']['table']['rpy_rad'])
    assert np.allclose(n, Rt[:, 2]) and np.allclose(O, np.array([0.9, 0.1, 0.5]) + Rt[:, 2] * 0.075)
    base = G.candidates(cfg)
    moved = G.candidates(c)
    O0 = C.table_frame(cfg)[0]
    R0 = C.rpy_matrix([0, 0, 0])
    for a, b in zip(base, moved):            # rigid transform of the whole hemisphere
        assert np.allclose(Rt @ (R0.T @ (a.position - O0)) + O, b.position, atol=1e-12)


def test_mount_offset_changes_flange_not_optical(cfg):
    c2 = copy.deepcopy(cfg)
    c2['camera']['T_flange_camera']['xyz_m'] = [0.01, -0.02, 0.15]
    cand = G.candidates(cfg)[7]
    T1, T2 = G.camera_pose(cfg, cand, 0.3), G.camera_pose(c2, cand, 0.3)
    assert np.allclose(T1, T2)
    F1, F2 = G.flange_target(cfg, T1), G.flange_target(c2, T2)
    assert not np.allclose(F1[:3, 3], F2[:3, 3])
    assert np.allclose(F2 @ C.T_flange_camera(c2), T2)


def test_orientation_look_at_orthonormal_continuous(cfg):
    O, u, v, n = C.table_frame(cfg)
    Q = C.look_at_point(cfg)
    for ring in G.rings(cfg):
        prev = None
        for c in [x for x in G.candidates(cfg) if x.ring == ring.index]:
            for roll in np.radians(cfg['camera_orientation']['roll_candidates_deg']):
                T = G.camera_pose(cfg, c, roll)
                R = T[:3, :3]
                assert np.isfinite(R).all()
                assert np.allclose(R.T @ R, np.eye(3), atol=1e-12) and abs(np.linalg.det(R) - 1) < 1e-12
                assert np.allclose(R[:, 2], (Q - c.position) / np.linalg.norm(Q - c.position))
                q = G.quat_xyzw(R)
                assert q[3] >= 0 and abs(np.linalg.norm(q) - 1) < 1e-12
                from scipy.spatial.transform import Rotation
                assert np.allclose(Rotation.from_quat(q).as_matrix(), R, atol=1e-12)   # scipy uses x,y,z,w
            x = G.camera_pose(cfg, c, 0.0)[:3, 0]
            if prev is not None:   # no flips along the ring: x axis turns by about one angular step
                assert np.degrees(np.arccos(np.clip(prev @ x, -1, 1))) < 360 / ring.n_points + 1
            prev = x


def test_pole_no_nan(cfg):
    c = copy.deepcopy(cfg)
    c['hemisphere']['include_pole'] = True
    pole = [x for x in G.candidates(c) if x.view_id == 'pole']
    assert len(pole) == 1 and len(G.candidates(c)) == 119      # pole reported separately, no parity forcing
    T = G.camera_pose(c, pole[0], 0.0)
    assert np.isfinite(T).all() and np.allclose(T[:3, 2], [0, 0, -1])


def test_roi_mode_changes_aim_only(cfg):
    c = copy.deepcopy(cfg)
    c['camera_orientation']['look_at'] = 'roi'
    c['camera_orientation']['roi_point_m'] = [0.95, 0.05, 0.65]
    a, b = G.candidates(cfg)[3], G.candidates(c)[3]
    assert np.allclose(a.position, b.position)               # hemisphere centre unchanged
    Tb = G.camera_pose(c, b, 0)
    d = np.array([0.95, 0.05, 0.65]) - b.position
    assert np.allclose(Tb[:3, 2], d / np.linalg.norm(d))
