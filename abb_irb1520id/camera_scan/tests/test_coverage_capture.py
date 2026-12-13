"""Section 11: coverage and capture state machine (no ROS needed)."""
import copy
import math
from pathlib import Path

import numpy as np

from abbscan import config as C, coverage, geometry as G

SCAN = Path(__file__).resolve().parents[1]


def _counts(cfg, views, extra=()):
    s = coverage.surface_samples(cfg)
    cnt = np.zeros(len(s['points']), int)
    for c in views:
        cnt += coverage.visibility(cfg, G.camera_pose(cfg, c, 0.0), s, extra)['visible']
    return s, cnt


def test_denominator_and_bottom_excluded(cfg):
    s = coverage.surface_samples(cfg)
    assert 'bottom' not in set(s['face'])
    sz = cfg['scene']['workpiece']['size_m']
    expect = sz[0] * sz[1] + 2 * sz[2] * (sz[0] + sz[1])
    assert math.isclose(s['area'].sum(), expect, rel_tol=1e-12)     # area, not vertex count


def test_obstacle_reduces_coverage(cfg):
    views = [c for c in G.candidates(cfg) if c.ring <= 1]
    s, base = _counts(cfg, views)
    # 4 cm box floating 6 cm above the plate centre blocks the near-axis views
    T = np.eye(4)
    T[:3, 3] = [0.88, 0.0, 0.71]
    s, blocked = _counts(cfg, views, [('blocker', T, np.array([0.08, 0.08, 0.02]))])
    a = coverage.summarize(cfg, s, base, 'base')['all_target_faces']['fraction_ge1']
    b = coverage.summarize(cfg, s, blocked, 'blocked')['all_target_faces']['fraction_ge1']
    assert blocked.sum() < base.sum() and b <= a


def test_roi_outside_fov_reduces_coverage(cfg):
    views = [c for c in G.candidates(cfg) if c.ring <= 1]
    s, base = _counts(cfg, views)
    c2 = copy.deepcopy(cfg)
    c2['camera_orientation']['look_at'] = 'roi'
    c2['camera_orientation']['roi_point_m'] = [0.88, 0.9, 0.65]     # far off the plate
    s2, moved = _counts(c2, views)
    assert moved.sum() < base.sum()


def test_removing_views_recomputes_without_changing_denominator(cfg):
    views = [c for c in G.candidates(cfg) if c.ring <= 1]
    s, full = _counts(cfg, views)
    s, part = _counts(cfg, views[::3])
    A = coverage.summarize(cfg, s, full, 'f')
    B = coverage.summarize(cfg, s, part, 'p')
    assert A['all_target_faces']['area_m2'] == B['all_target_faces']['area_m2']
    k = cfg['coverage']['min_views']
    assert B['all_target_faces'][f'fraction_ge{k}'] <= A['all_target_faces'][f'fraction_ge{k}']


def test_range_and_incidence_checked_per_sample(cfg):
    s = coverage.surface_samples(cfg)
    ring75 = [c for c in G.candidates(cfg) if c.ring == 4][0]
    vis = coverage.visibility(cfg, G.camera_pose(cfg, ring75, 0), s)
    top = s['face'] == 'top'
    # alpha = 75 deg > max_incidence 70 deg: no top sample may count, even if inside the FOV
    assert not vis['visible'][top].any() and vis['in_fov'][top].any()


def _sm():
    from abbscan.capture import CaptureStateMachine
    return CaptureStateMachine


def test_capture_ready_only_after_stable_window():
    SM = _sm()
    sm = SM(np.zeros(6), 0.002, 0.005, 0.15, 2.0)
    t = 0.0
    for k in range(20):          # moving: never ready
        assert sm.update(t, np.full(6, 0.01 * (20 - k)), np.full(6, 0.05)) == 'settling'
        t += 0.01
    states = []
    for k in range(30):          # inside tolerance
        states.append(sm.update(t, np.full(6, 0.0005), np.full(6, 0.001)))
        t += 0.01
    first = states.index('ready')
    assert 14 <= first <= 16      # 0.15 s window at 10 ms samples


def test_disturbance_resets_window_and_timeout_gives_no_capture():
    SM = _sm()
    sm = SM(np.zeros(6), 0.002, 0.005, 0.15, 0.5)
    t = 0.0
    for k in range(12):
        sm.update(t, np.zeros(6), np.zeros(6))
        t += 0.01
    sm.update(t, np.full(6, 0.01), np.zeros(6))       # disturbance before the window completes
    assert sm.state == 'settling'
    while sm.state == 'settling':                      # stays outside tolerance -> timeout
        t += 0.01
        sm.update(t, np.full(6, 0.01), np.zeros(6))
    assert sm.state == 'settle_timeout'
