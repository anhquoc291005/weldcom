"""Section 11: IK, FK consistency, singularity, transitions, limits (requires the built MoveIt tool)."""
import copy
import math

import mujoco
import numpy as np
import pytest

from abbscan import config as C, geometry as G, ik, moveit_bridge as mb, planner

pytestmark = pytest.mark.skipif(not mb.TOOL.exists(), reason='run camera_scan/build.sh first')


def _eval(cfg, gen, poses, states=(), seeds=None, n_random=16):
    f = cfg['feasibility']
    req = {'mode': 'evaluate', 'seed': 7, 'kdl_random_seeds': n_random, 'kdl_timeout_s': f['kdl_timeout_s'],
           'dedupe_tol_rad': f['dedupe_tol_rad'], 'fk_tol_m': f['fk_tol_m'], 'fk_tol_rad': f['fk_tol_rad'],
           'poses': [{'id': str(i), 'T': T.tolist(), 'seeds': (seeds[i] if seeds else [])} for i, T in enumerate(poses)],
           'states': [list(map(float, q)) for q in states]}
    return mb.run(cfg, req, gen)


def test_ik_reachable_fk_independent(cfg, gen):
    cand = G.candidates(cfg)[5]                               # ring 15 deg, near side
    T = G.camera_pose(cfg, cand, 0.0)
    an = ik.analytic_solutions(cfg, [T], 180, workers=1)[0]
    res = _eval(cfg, gen, [T], seeds=[an])['poses'][0]
    assert res['solutions'], 'expected a reachable pose'
    robot = ik.camera_robot(cfg)                              # independent FK (kinematics/model.py)
    for s in res['solutions']:
        Tf = robot.fk(np.array(s['q']))
        assert np.linalg.norm(Tf[:3, 3] - T[:3, 3]) < 1e-6
        assert np.allclose(Tf[:3, :3], T[:3, :3], atol=1e-6)
        assert s['within_bounds']


def test_ik_search_failed_reported(cfg, gen, tmp_path):
    far = G.Candidate('far', 0, 0, 0.3, 0.0, 0.328, np.array([2.6, 0.0, 0.9]))
    views, _ = planner.evaluate_views(cfg, [far], gen, tmp_path / 'log.txt', workers=1)
    assert views[0]['n_solutions'] == 0 and views[0]['kinematic_status'] == 'ik_search_failed'
    assert not views[0]['plannable']


def test_fk_consistency_moveit_python_mujoco(cfg, gen):
    rng = np.random.default_rng(3)
    qs = rng.uniform([-1, -0.8, -0.8, -2, -1.2, -2], [1, 1.2, 1.0, 2, 2, 2], size=(12, 6))
    st = _eval(cfg, gen, [], states=qs)['states']
    m = mujoco.MjModel.from_xml_path(str(gen / 'abb_camera_scene.xml'))
    d = mujoco.MjData(m)
    robot = ik.camera_robot(cfg)
    for q, s in zip(qs, st):
        Tm = np.array(s['T_colmajor']).reshape(4, 4, order='F')
        Tp = robot.fk(q)
        d.qpos[:] = q
        mujoco.mj_forward(m, d)
        assert np.allclose(Tm, Tp, atol=1e-9)
        assert np.allclose(d.site('camera_optical').xpos, Tm[:3, 3], atol=1e-9)
        Rj = d.site('camera_optical').xmat.reshape(3, 3)
        assert np.allclose(Rj, Tm[:3, :3], atol=1e-9)


def test_singularity_detected_on_real_model_and_alternatives(cfg, gen):
    """Search the actual model for a near-singular state (not an assumed q5=0), check classification,
    verify sigma independently, and check whether another roll/branch reaches the same optical point."""
    rng = np.random.default_rng(11)
    qs = rng.uniform([-0.5, -0.5, -0.5, -1.5, -0.6, -1.5], [0.5, 0.8, 0.6, 1.5, 0.6, 1.5], size=(300, 6))
    st = [s for s in _eval(cfg, gen, [], states=qs)['states'] if not s['collision']]
    worst = min(st, key=lambda s: s['sigma_min_scaled'])
    f = cfg['feasibility']
    assert worst['sigma_min_scaled'] < f['sigma_reject']
    s = dict(worst, fk_position_error_m=0.0, fk_orientation_error_rad=0.0)
    rej, warn = planner.classify_solution(cfg, s)
    assert 'near_singularity' in rej
    # independent sigma from the Python Jacobian (same reference point and scaling)
    robot = ik.camera_robot(cfg)
    T, J, _ = robot.fk_jacobian(np.array(worst['q']))
    Js = J.copy()
    Js[:3] /= f['jacobian_L_m']
    assert abs(np.linalg.svd(Js, compute_uv=False).min() - worst['sigma_min_scaled']) < 1e-6
    # alternatives for the same optical point: other rolls about optical z
    poses = []
    for roll in np.radians([0, 45, 90, 135, 180, -45, -90, -135]):
        Tr = T.copy()
        Tr[:3, :3] = T[:3, :3] @ G.rot_z(roll)
        poses.append(Tr)
    an = ik.analytic_solutions(cfg, poses, 180, workers=2)
    res = _eval(cfg, gen, poses, seeds=an)['poses']
    sols = [x for p in res for x in p['solutions']]
    assert sols, 'the singular state itself must be found again'
    best = max(x['sigma_min_scaled'] for x in sols)
    # report-or-rescue: either a better-conditioned alternative exists, or every alternative is also flagged
    flagged = [planner.classify_solution(cfg, x) for x in sols]
    assert best >= f['sigma_reject'] or all('near_singularity' in r for r, _ in flagged)


def _seg(cfg, gen, a, b, extra=(), planners=None):
    c = copy.deepcopy(cfg)
    if planners:
        c['motion']['planners'] = planners
    req = mb.transition_request(c, [{'id': 't', 'start': list(map(float, a)), 'goal': list(map(float, b))}])
    return mb.run(c, req, gen, extra_boxes=extra)['segments'][0]


def test_transition_obstacle_detected_and_replanned(cfg, gen):
    home = np.array(cfg['robot']['home_q_rad'])
    goal = np.array([0.6, 0.1, 0.0, 0.0, 1.1, 0.0])
    mid = (home + goal) / 2
    p_mid = ik.camera_robot(cfg).fk(mid)[:3, 3]
    T = np.eye(4)
    T[:3, 3] = p_mid
    box = {'name': 'blocker', 'T_world_box': T.tolist(), 'size_m': [0.06, 0.06, 0.06]}
    free = _seg(cfg, gen, home, goal)
    assert free['ok'] and free['planner'] == 'pilz_ptp'
    r = _seg(cfg, gen, home, goal, extra=[box])
    first = r['attempts'][0]
    assert first['planner'] == 'pilz_ptp' and not first['ok']
    assert 'collision' in first['reason'] or 'clearance' in first['reason']
    if r['ok']:                      # replanned around the box by OMPL and re-validated
        assert r['planner'] == 'ompl_rrtconnect' and r['min_clearance_m'] >= cfg['feasibility']['clearance_reject_m']
    else:
        assert all(not a['ok'] for a in r['attempts'])


def test_transition_through_wrist_singularity_detected(cfg, gen):
    a = np.array([0.0, 0.2, 0.0, 0.0, 0.4, 0.0])
    b = np.array([0.0, 0.2, 0.0, 0.0, -0.4, 0.0])           # straight joint path crosses q5 = 0
    r = _seg(cfg, gen, a, b, planners=['pilz_ptp'])
    assert not r['ok'] and 'near_singularity' in r['attempts'][0]['reason']


def test_limits_and_no_2pi_wrap(cfg, gen):
    lim = mb.limits(cfg)
    a = np.array([0.0, -0.1, 0.1, 0.0, 1.1, 3.40])
    b = np.array([0.0, -0.1, 0.1, 0.0, 1.1, -3.40])           # J6 range +-3.491: must turn through 0
    r = _seg(cfg, gen, a, b)
    assert r['ok']
    q = np.array([p['q'] for p in r['points']])
    dq = np.array([p['dq'] for p in r['points']])
    ddq = np.array([p['ddq'] for p in r['points']])
    assert np.all(np.abs(q[:, 5]) <= 3.491 + 1e-9)
    assert np.all(np.diff(q[:, 5]) <= 1e-9)                   # monotonic, no jump across +-pi
    assert abs(q[-1, 5] - q[0, 5]) > 6.7
    vs, as_ = cfg['motion']['velocity_scaling'], cfg['motion']['acceleration_scaling']
    vmax = np.array([lim[f'joint_{i}']['max_velocity'] for i in range(1, 7)]) * vs
    amax = np.array([lim[f'joint_{i}']['max_acceleration'] for i in range(1, 7)]) * as_
    assert np.all(np.abs(dq) <= vmax * 1.02) and np.all(np.abs(ddq) <= amax * 1.02)
    assert np.allclose(dq[0], 0, atol=1e-6) and np.allclose(dq[-1], 0, atol=1e-6)   # rest at both ends
