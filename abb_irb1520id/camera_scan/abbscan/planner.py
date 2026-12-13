"""Candidate evaluation, IK-solution sequencing (layered graph + lazy edge validation) and trajectory assembly."""
from __future__ import annotations

import math
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

import numpy as np

from . import coverage, geometry, ik, moveit_bridge as mb
from .config import look_at_point

REJECT = ('fk_mismatch', 'joint_limit', 'collision', 'insufficient_clearance', 'near_singularity')


def classify_solution(cfg, s):
    f = cfg['feasibility']
    rej, warn = [], []
    if not s['within_bounds']:
        rej.append('joint_limit')
    if s['fk_position_error_m'] > f['fk_tol_m'] or s['fk_orientation_error_rad'] > f['fk_tol_rad']:
        rej.append('fk_mismatch')
    if s['collision']:
        rej.append('collision')
    elif min(s['clearance_m'], s['self_clearance_m']) < f['clearance_reject_m']:
        rej.append('insufficient_clearance')
    elif s['clearance_m'] < f['clearance_warn_m']:
        warn.append('insufficient_clearance')
    if s['sigma_min_scaled'] < f['sigma_reject']:
        rej.append('near_singularity')
    elif s['sigma_min_scaled'] < f['sigma_warn']:
        warn.append('near_singularity')
    if s['joint_margin_rad'] < f['joint_margin_warn_rad']:
        warn.append('near_joint_limit')
    return rej, warn


def evaluate_views(cfg, cands, gen_dir, log, workers=4):
    """IK over every (view, roll); returns per-view records with all solutions and reasons."""
    rolls = [math.radians(r) for r in cfg['camera_orientation']['roll_candidates_deg']]
    f = cfg['feasibility']
    jobs = []
    for c in cands:
        for r in rolls:
            jobs.append((c, r, geometry.camera_pose(cfg, c, r)))
    t0 = time.time()
    seeds = ik.analytic_solutions(cfg, [T for _, _, T in jobs], f['analytic_scan_samples']) if f.get('analytic_ik', True) \
        else [[] for _ in jobs]
    t_analytic = time.time() - t0
    poses = [{'id': f'{c.view_id}|{r:.6f}', 'T': T.tolist(), 'seeds': s} for (c, r, T), s in zip(jobs, seeds)]
    chunks = [poses[i::workers] for i in range(workers)]
    base = {'mode': 'evaluate', 'kdl_random_seeds': f['kdl_random_seeds'], 'kdl_timeout_s': f['kdl_timeout_s'],
            'dedupe_tol_rad': f['dedupe_tol_rad'], 'fk_tol_m': f['fk_tol_m'], 'fk_tol_rad': f['fk_tol_rad'], 'states': []}
    t1 = time.time()
    with ThreadPoolExecutor(workers) as ex:
        results = list(ex.map(lambda k: mb.run(cfg, {**base, 'seed': int(cfg['run']['seed']) + k, 'poses': chunks[k]},
                                               gen_dir, log), range(workers)))
    t_moveit = time.time() - t1
    by_id = {p['id']: p for r in results for p in r['poses']}
    samples = coverage.surface_samples(cfg)
    near, far = cfg['camera']['range_recommended_m']
    views = []
    for c in cands:
        rec = {'view_id': c.view_id, 'ring': c.ring, 'index': c.index, 'alpha_rad': c.alpha, 'phi_rad': c.phi,
               'radius_m': c.radius_m, 'position_m': c.position.tolist(), 'look_at_m': look_at_point(cfg).tolist(),
               'variants': []}
        T0 = geometry.camera_pose(cfg, c, 0.0)
        rec['aim_depth_m'] = float(coverage.aim_depth(cfg, T0))
        vis = coverage.visibility(cfg, T0, samples)
        rec['visible_samples'] = int(vis['visible'].sum())
        rec['in_fov_samples'] = int(vis['in_fov'].sum())
        rec['out_of_range_in_fov_samples'] = int((vis['in_fov'] & ~vis['in_range']).sum())
        optical = []
        if not (near <= rec['aim_depth_m'] <= far):
            optical.append('out_of_range')
        if rec['in_fov_samples'] == 0:
            optical.append('out_of_fov')
        geom_ok = vis['in_fov'] & vis['in_range'] & vis['incidence_ok']
        rec['occluded_samples'] = int((geom_ok & vis['occluded']).sum())
        if geom_ok.any() and not (geom_ok & ~vis['occluded']).any():
            optical.append('occluded')
        elif rec['in_fov_samples'] and rec['visible_samples'] == 0:
            optical.append('no_valid_surface_samples')   # all in-FOV samples fail range and/or incidence
        rec['optical_reasons'] = optical
        n_sol = 0
        for r in rolls:
            p = by_id[f'{c.view_id}|{r:.6f}']
            T = geometry.camera_pose(cfg, c, r)
            for s in p['solutions']:
                rej, warn = classify_solution(cfg, s)
                s.update(roll_rad=r, reject=rej, warnings=warn, usable=not rej)
                n_sol += 1
            rec['variants'].append({'roll_rad': r, 'T_base_camera': T.tolist(),
                                    'T_base_flange': geometry.flange_target(cfg, T).tolist(),
                                    'analytic_verified': p['analytic_verified'], 'kdl_converged': p['kdl_converged'],
                                    'kdl_attempts': p['kdl_attempts'], 'solutions': p['solutions']})
        usable = [s for v in rec['variants'] for s in v['solutions'] if s['usable']]
        rec['n_solutions'] = n_sol
        rec['n_usable'] = len(usable)
        if n_sol == 0:
            rec['kinematic_status'] = 'ik_search_failed'
            rec['kinematic_reasons'] = ['ik_search_failed']
        elif not usable:
            cnt = Counter(x for v in rec['variants'] for s in v['solutions'] for x in s['reject'])
            rec['kinematic_status'] = cnt.most_common(1)[0][0]
            rec['kinematic_reasons'] = sorted(cnt)
        else:
            rec['kinematic_status'] = 'reachable'
            rec['kinematic_reasons'] = []
        policy = cfg['feasibility'].get('optical_policy', 'warn')
        optical_reject = optical if policy == 'reject' else []
        rec['plannable'] = bool(usable) and not optical_reject
        views.append(rec)
    stats = {'analytic_ik_s': t_analytic, 'moveit_evaluate_s': t_moveit, 'poses_evaluated': len(jobs),
             'rolls': len(rolls), 'workers': workers}
    return views, stats


def ring_order(cfg, views):
    """Inner->outer rings, alternating direction (zig-zag), each ring starting nearest the previous end."""
    zig = cfg['motion'].get('zigzag', True)
    rings = sorted(set(v['ring'] for v in views))
    if cfg['motion'].get('ring_order', 'inner_to_outer') == 'outer_to_inner':
        rings = rings[::-1]
    order, last_phi = [], None
    for k, r in enumerate(rings):
        ring = sorted([v for v in views if v['ring'] == r], key=lambda v: v['phi_rad'])
        if not ring:
            continue
        if zig and k % 2 == 1:
            ring = ring[::-1]
        if last_phi is not None:
            d = [abs(math.atan2(math.sin(v['phi_rad'] - last_phi), math.cos(v['phi_rad'] - last_phi))) for v in ring]
            s = int(np.argmin(d))
            ring = ring[s:] + ring[:s]
        order += ring
        last_phi = ring[-1]['phi_rad']
    return order


def _vmax(cfg):
    lim = mb.limits(cfg)
    m = cfg['motion']
    v = np.array([lim[j]['max_velocity'] for j in cfg['robot']['joint_names']]) * m['velocity_scaling']
    a = np.array([lim[j]['max_acceleration'] for j in cfg['robot']['joint_names']]) * m['acceleration_scaling']
    return v, a


def move_time(qa, qb, v, a):
    """Lower bound of a rest-to-rest synchronized move (trapezoid/triangle per joint)."""
    d = np.abs(np.asarray(qb) - np.asarray(qa))
    tri = 2 * np.sqrt(d / a)
    trap = d / v + v / a
    return float(np.max(np.where(d <= v * v / a, tri, trap)))


def node_cost(cfg, s):
    f = cfg['feasibility']
    return 0.5 * max(0.0, f['sigma_warn'] - s['sigma_min_scaled']) / f['sigma_warn'] + 0.25 * len(s['warnings'])


def sequence(cfg, views, home, end, gen_dir, log, max_skip=2):
    """Layered graph: layer = view (in ring order), node = usable IK solution (roll variant included).

    Edges are scored by an estimated move time; the shortest path is found by DP, then every edge on it is
    planned/validated with MoveIt (lazy evaluation). Failed edges get infinite cost and DP is repeated.
    Skipping a layer is allowed with a large penalty; skipped views become transition_failed.
    """
    v, a = _vmax(cfg)
    budget = int(cfg['feasibility']['max_solutions_per_view'])
    order = [vw for vw in ring_order(cfg, views) if vw['plannable']]
    layers = [[{'q': np.array(cfg['robot']['home_q_rad'], float), 'view': None, 'sol': None}]]
    for vw in order:
        sols = [s for var in vw['variants'] for s in var['solutions'] if s['usable']]
        sols.sort(key=lambda s: (node_cost(cfg, s), -s['sigma_min_scaled']))
        layers.append([{'q': np.array(s['q']), 'view': vw, 'sol': s} for s in sols[:budget]])
    layers.append([{'q': np.array(end, float), 'view': None, 'sol': None}])
    skip_penalty = 1000.0
    validated = {}    # (layer_i, node_i, layer_j, node_j) -> transition result (ok or failed)
    stats = {'dp_iterations': 0, 'edges_planned': 0, 'edges_failed': 0, 'node_budget_per_view': budget,
             'layers': len(layers), 'nodes': sum(len(L) for L in layers)}

    Q = [np.array([nd['q'] for nd in L]) for L in layers]
    NC = [np.array([node_cost(cfg, nd['sol']) if nd['sol'] is not None else 0.0 for nd in L]) for L in layers]
    C = {}
    for j in range(1, len(layers)):
        for i in range(max(0, j - 1 - max_skip), j):
            d = np.abs(Q[j][None, :, :] - Q[i][:, None, :])
            tri = 2 * np.sqrt(d / a)
            trap = d / v + v / a
            t_ij = np.max(np.where(d <= v * v / a, tri, trap), axis=2)
            C[(i, j)] = t_ij + NC[j][None, :] + skip_penalty * (j - i - 1)

    for it in range(int(cfg['motion']['max_dp_iterations'])):
        stats['dp_iterations'] = it + 1
        cost = [np.full(len(L), np.inf) for L in layers]
        back = [[None] * len(L) for L in layers]
        cost[0][0] = 0.0
        for j in range(1, len(layers)):
            for i in range(max(0, j - 1 - max_skip), j):
                tot = cost[i][:, None] + C[(i, j)]
                n_best = np.argmin(tot, axis=0)
                c_best = tot[n_best, np.arange(tot.shape[1])]
                better = c_best < cost[j]
                for m in np.nonzero(better)[0]:
                    back[j][m] = (i, int(n_best[m]))
                cost[j] = np.where(better, c_best, cost[j])
        if not np.isfinite(cost[-1][0]):
            return None, validated, layers, stats
        path = [(len(layers) - 1, 0)]
        while path[-1] != (0, 0):
            path.append(back[path[-1][0]][path[-1][1]])
        path = path[::-1]
        todo = [(p, q) for p, q in zip(path[:-1], path[1:]) if (p[0], p[1], q[0], q[1]) not in validated]
        if not todo:
            stats['final_cost'] = float(cost[-1][0])
            return path, validated, layers, stats
        segs = [{'id': f'{p[0]}.{p[1]}-{q[0]}.{q[1]}', 'start': layers[p[0]][p[1]]['q'].tolist(),
                 'goal': layers[q[0]][q[1]]['q'].tolist()} for p, q in todo]
        res = mb.run(cfg, mb.transition_request(cfg, segs), gen_dir, log)
        for (p, q), r in zip(todo, res['segments']):
            validated[(p[0], p[1], q[0], q[1])] = r
            if not r['ok']:
                C[(p[0], q[0])][p[1], q[1]] = np.inf
            stats['edges_planned'] += 1
            stats['edges_failed'] += int(not r['ok'])
    return None, validated, layers, stats


def assemble(cfg, path, validated, layers):
    """Concatenate validated segments with stop-and-capture dwells into one timed plan."""
    m = cfg['motion']
    dwell = float(m['settle_window_s']) + float(m['acquisition_time_s'])
    segments, rows, t = [], [], 0.0
    names = cfg['robot']['joint_names']
    n_caps = sum(1 for (i, n) in path if layers[i][n]['view'] is not None)
    k_cap = 0
    for (p, q) in zip(path[:-1], path[1:]):
        r = validated[(p[0], p[1], q[0], q[1])]
        target = layers[q[0]][q[1]]
        phase = 'approach' if p[0] == 0 else ('return' if target['view'] is None else 'transition')
        seg = {'segment_id': len(segments), 'phase': phase, 'planner': r['planner'], 'attempts': r['attempts'],
               'from_view': layers[p[0]][p[1]]['view']['view_id'] if layers[p[0]][p[1]]['view'] else 'home',
               'to_view': target['view']['view_id'] if target['view'] else 'home',
               'skipped_views': [layers[k][0]['view']['view_id'] for k in range(p[0] + 1, q[0])],
               't_start_s': t, 'duration_s': r['duration_s'], 'points': r['points'],
               'min_sigma_scaled': r['min_sigma_scaled'], 'min_clearance_m': r['min_clearance_m'],
               'min_self_clearance_m': r['min_self_clearance_m'], 'validation_samples': r['validation_samples'],
               'max_velocity_ratio': r['max_velocity_ratio'], 'max_acceleration_ratio': r['max_acceleration_ratio']}
        for pt in r['points']:
            rows.append([t + pt['t'], phase, seg['segment_id'], seg['to_view'], *pt['q'], *pt['dq'], *pt['ddq']])
        t += r['duration_s']
        if target['view'] is not None:
            k_cap += 1
            seg['capture'] = {'view_id': target['view']['view_id'], 'q_target': target['q'].tolist(),
                              'roll_rad': target['sol']['roll_rad'], 't_arrive_s': t, 'capture_index': k_cap}
            last = r['points'][-1]
            rows.append([t + dwell, 'capture_dwell', seg['segment_id'], seg['to_view'], *last['q'], *[0.0] * 12])
            t += dwell
        segments.append(seg)
    header = ['time_s', 'phase', 'segment_id', 'view_id'] + [f'{j}_q_rad' for j in names] + \
             [f'{j}_dq_rad_s' for j in names] + [f'{j}_ddq_rad_s2' for j in names]
    return segments, header, rows, {'planned_motion_s': sum(s['duration_s'] for s in segments),
                                    'planned_dwell_s': dwell * n_caps, 'planned_total_s': t, 'captures': n_caps}
