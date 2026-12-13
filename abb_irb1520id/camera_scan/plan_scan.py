#!/usr/bin/env python3
"""Plan an ABB IRB1520ID hemisphere camera scan (stages A-D) and write the hand-off files.

    python abb_irb1520id/camera_scan/plan_scan.py --config abb_irb1520id/camera_scan/config/scan_r328.yaml

Each run writes a NEW directory camera_scan/results/<name>_<UTC time>/ and never reuses older results.
summary.json is written first with status=in_progress so a failed run still leaves a structured diagnosis.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import platform
import subprocess
import sys
import time
import traceback
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from abbscan import config as C, coverage, geometry, model_builder, moveit_bridge as mb, planner, report  # noqa: E402


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git_rev():
    try:
        return subprocess.run(['git', '-C', str(C.REPO_ROOT), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    except OSError:
        return None


def write_json(path, data):
    Path(path).write_text(json.dumps(data, indent=2, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)))


def phase_search(cfg, views, gen, log):
    """Rotate the phase of a WHOLE ring (spacing and even N unchanged) when some views are not plannable."""
    fracs = [f for f in cfg['hemisphere'].get('phase_search_fractions', [0.0]) if f > 0]
    rings = geometry.rings(cfg)
    chosen, tried, all_views = {}, {}, list(views)
    for ring in rings:
        base = [v for v in views if v['ring'] == ring.index]
        best = (sum(v['plannable'] for v in base), 0.0, base)
        tried[ring.index] = [{'fraction': 0.0, 'phase_rad': ring.phase, 'plannable': best[0], 'n': ring.n_points}]
        if best[0] < ring.n_points and fracs:
            for frac in fracs:
                ph = ring.phase + frac * 2 * math.pi / ring.n_points
                cands = [c for c in geometry.candidates(cfg, {ring.index: ph}) if c.ring == ring.index]
                for c in cands:
                    c.view_id = f'{c.view_id}_ph{int(round(frac * 100)):02d}'
                vs, _ = planner.evaluate_views(cfg, cands, gen, log)
                for v in vs:
                    v['phase_fraction'] = frac
                all_views += vs
                n = sum(v['plannable'] for v in vs)
                tried[ring.index].append({'fraction': frac, 'phase_rad': ph, 'plannable': n, 'n': ring.n_points})
                if n > best[0]:
                    best = (n, frac, vs)
        chosen[ring.index] = best
    selected = []
    for idx, (n, frac, vs) in chosen.items():
        for v in vs:
            v['phase_fraction'] = frac
            v['selected_phase_set'] = True
        selected += vs
    for v in all_views:
        v.setdefault('phase_fraction', 0.0)
        v.setdefault('selected_phase_set', False)
    return selected, all_views, tried


def sigma_survey(cfg, gen, log, n=600):
    """Distribution of sigma_min (scaled Jacobian at camera_optical) over random collision-free states."""
    rng = np.random.default_rng(int(cfg['run']['seed']))
    import xml.etree.ElementTree as E
    urdf = E.parse(gen / 'abb_camera.urdf').getroot()
    lim = np.array([[float(urdf.find(f"joint[@name='{j}']/limit").get(k)) for k in ('lower', 'upper')]
                    for j in cfg['robot']['joint_names']])
    qs = rng.uniform(lim[:, 0], lim[:, 1], size=(n, 6))
    r = mb.run(cfg, {'mode': 'evaluate', 'poses': [], 'states': qs.tolist()}, gen, log)
    sig = np.array([s['sigma_min_scaled'] for s in r['states'] if not s['collision']])
    q5 = np.array([abs(s['q'][4]) for s in r['states'] if not s['collision']])
    return {'random_states': n, 'collision_free': int(len(sig)), 'seed': int(cfg['run']['seed']),
            'sigma_percentiles': {str(p): float(np.percentile(sig, p)) for p in (1, 5, 10, 25, 50)},
            'sigma_min_observed': float(sig.min()),
            'threshold_percentile_rank': {
                'sigma_reject': float((sig < cfg['feasibility']['sigma_reject']).mean() * 100),
                'sigma_warn': float((sig < cfg['feasibility']['sigma_warn']).mean() * 100)},
            'note': 'sigma_warn/sigma_reject are SIMULATION criteria placed against this survey of the model actually '
                    'used (percentile ranks above): states below sigma_reject are the low tail dominated by the wrist '
                    'singularity (q5 ~ 0) and arm extension/folding. They are not ABB operating limits.',
            'corr_sigma_abs_q5': float(np.corrcoef(sig, q5)[0, 1])}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=str(C.SCAN_ROOT / 'config/scan_r328.yaml'))
    ap.add_argument('--set', action='append', default=[], help='override, e.g. hemisphere.radius_m=0.45')
    ap.add_argument('--out', help='explicit output directory (must not exist)')
    ap.add_argument('--workers', type=int, default=4)
    args = ap.parse_args(argv)
    cfg = C.load(args.config)
    for item in args.set:
        k, v = item.split('=', 1)
        cfg = C.override(cfg, k, v)
    stamp = dt.datetime.now(dt.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    run_id = f"{cfg['run']['name']}_{stamp}"
    out = Path(args.out) if args.out else C.ABB_ROOT / cfg['run']['output_root'] / run_id
    out.mkdir(parents=True, exist_ok=False)
    log = out / 'planning.log'
    summary = {'run_id': run_id, 'status': 'in_progress', 'stage': 'A', 'geometry_valid': False,
               'trajectory_valid': False, 'coverage_target_met': False, 'simulation_completed': False,
               'hardware_validated': False, 'errors': [], 'warnings': []}
    write_json(out / 'summary.json', summary)
    t_start = time.time()
    try:
        # ---------- A: models ----------
        gen = model_builder.build_all(cfg, out / 'generated')
        if not mb.TOOL.exists():
            mb.build_tool(out / 'build_tool.log')
        (out / 'resolved_config.yaml').write_text(yaml.safe_dump(C.resolved(cfg), sort_keys=False, allow_unicode=True))
        O, u, v, n = C.table_frame(cfg)
        home = cfg['robot']['home_q_rad']
        end = cfg['robot'].get('end_q_rad') or home
        hs = mb.run(cfg, {'mode': 'evaluate', 'poses': [], 'states': [home, end]}, gen, log)['states']
        home_check = [{'q': s['q'], 'within_bounds': s['within_bounds'], 'collision': s['collision'],
                       'clearance_m': s['clearance_m'], 'self_clearance_m': s['self_clearance_m'],
                       'sigma_min_scaled': s['sigma_min_scaled'], 'reject_warn': planner.classify_solution(cfg, {
                           **s, 'fk_position_error_m': 0.0, 'fk_orientation_error_rad': 0.0})} for s in hs]
        if any(h['reject_warn'][0] for h in home_check):
            raise RuntimeError(f'home/end configuration invalid: {home_check}')
        # ---------- B: candidates ----------
        summary['stage'] = 'B'
        write_json(out / 'summary.json', summary)
        cands = geometry.candidates(cfg)
        rings = geometry.rings(cfg)
        # ---------- C: feasibility ----------
        summary['stage'] = 'C'
        write_json(out / 'summary.json', summary)
        views, eval_stats = planner.evaluate_views(cfg, cands, gen, log, args.workers)
        views, all_views, phase_tried = phase_search(cfg, views, gen, log)
        survey = sigma_survey(cfg, gen, log)
        # ---------- D: sequence + transitions ----------
        summary['stage'] = 'D'
        write_json(out / 'summary.json', summary)
        t_seq = time.time()
        path, validated, layers, seq_stats = planner.sequence(cfg, views, home, end, gen, log)
        seq_stats['wall_s'] = time.time() - t_seq
        if path is None:
            segments, header, rows, timing = [], [], [], {}
            summary['errors'].append('no connected sequence found (see validation.json transitions)')
        else:
            segments, header, rows, timing = planner.assemble(cfg, path, validated, layers)
        captured_ids = {s['capture']['view_id'] for s in segments if 'capture' in s}
        skipped = {vid for s in segments for vid in s['skipped_views']}
        for vw in views:
            if not vw['plannable']:
                vw['status'] = vw['kinematic_status'] if vw['kinematic_status'] != 'reachable' else vw['optical_reasons'][0]
            elif vw['view_id'] in captured_ids:
                vw['status'] = 'accepted'
            else:
                vw['status'] = 'transition_failed'
            sel = next((s for s in segments if s.get('capture', {}).get('view_id') == vw['view_id']), None)
            vw['selected'] = sel['capture'] if sel else None
            warns = set(vw['optical_reasons'])
            if sel:
                q = np.array(sel['capture']['q_target'])
                s = min((x for var in vw['variants'] for x in var['solutions']),
                        key=lambda x: np.max(np.abs(np.array(x['q']) - q)))
                warns |= set(s['warnings'])
                vw['selected_solution'] = s
            if cfg['camera'].get('projector_geometry') is None:
                warns.add('projector_visibility_not_evaluated')
            vw['warnings'] = sorted(warns)
        for vw in all_views:
            vw.setdefault('status', 'not_selected_phase_set')
        # coverage: (1) all geometric candidates, (2) planned captures
        samples = coverage.surface_samples(cfg)
        cnt_geo = np.zeros(len(samples['points']), int)
        cnt_plan = np.zeros(len(samples['points']), int)
        reasons = {'not_in_fov': np.zeros(len(samples['points']), int), 'out_of_range': np.zeros(len(samples['points']), int),
                   'incidence': np.zeros(len(samples['points']), int), 'occluded': np.zeros(len(samples['points']), int)}
        for vw in views:
            T0 = np.array(vw['variants'][0]['T_base_camera'])
            vis = coverage.visibility(cfg, T0, samples)
            cnt_geo += vis['visible']
            if vw['selected']:
                T = next(np.array(var['T_base_camera']) for var in vw['variants']
                         if abs(var['roll_rad'] - vw['selected']['roll_rad']) < 1e-9)
                vis = coverage.visibility(cfg, T, samples)
                cnt_plan += vis['visible']
                reasons['not_in_fov'] += ~vis['in_fov']
                reasons['out_of_range'] += vis['in_fov'] & ~vis['in_range']
                reasons['incidence'] += vis['in_fov'] & vis['in_range'] & ~vis['incidence_ok']
                reasons['occluded'] += vis['in_fov'] & vis['in_range'] & vis['incidence_ok'] & vis['occluded']
        cov_geo = coverage.summarize(cfg, samples, cnt_geo, 'all requested candidate views (geometry only, upper bound)')
        cov_plan = coverage.summarize(cfg, samples, cnt_plan, 'planned capture views (selected roll)')
        k = cfg['coverage']['min_views']
        top_frac = cov_plan['faces'].get('top', {}).get(f'fraction_ge{k}', 0.0)
        cov = {'definition': {'target': cfg['coverage']['target'], 'denominator': 'area of target faces (m^2), area-weighted samples',
                              'sample_spacing_m': cfg['coverage']['sample_spacing_m'], 'samples': int(len(samples['points'])),
                              'excluded': samples['excluded'], 'max_incidence_deg': cfg['coverage']['max_incidence_deg'],
                              'range_m': cfg['camera']['range_recommended_m'], 'image_margin_fraction': cfg['camera']['image_margin_fraction'],
                              'min_views': k, 'target_fraction_top': cfg['coverage']['target_fraction_top']},
               'geometric_candidates': cov_geo, 'planned': cov_plan,
               'planned_missing_reason_counts_per_sample_mean': {kk: float(vv.mean()) for kk, vv in reasons.items()},
               'not_evaluated': ['robot_self_occlusion', 'projector_visibility_not_evaluated', 'reflectance/focus/SNR',
                                 'reconstruction quality'],
               'target_met': bool(top_frac >= cfg['coverage']['target_fraction_top'])}
        np.savez_compressed(out / 'coverage_samples.npz', points=samples['points'], normals=samples['normals'],
                            area=samples['area'], face=samples['face'], count_geometric=cnt_geo, count_planned=cnt_plan)
        write_json(out / 'coverage.json', cov)
        # ---------- exports ----------
        report.write_candidates(out, cfg, all_views)
        report.write_ik(out, all_views)
        report.write_selected(out, cfg, segments, views)
        if rows:
            with open(out / 'joint_trajectory.csv', 'w', newline='') as fh:
                w = csv.writer(fh)
                w.writerow(header)
                w.writerows(rows)
            write_json(out / 'plan_segments.json', {'joint_names': cfg['robot']['joint_names'], 'home_q_rad': home,
                                                    'end_q_rad': end, 'segments': segments})
        n_req = len(views)
        planned = len(captured_ids)
        reach = sum(v['plannable'] for v in views)
        transitions = [{'edge': f'{k_[0]}.{k_[1]}->{k_[2]}.{k_[3]}', **{kk: vv for kk, vv in r.items() if kk != 'points'}}
                       for k_, r in validated.items()]
        segs_ok = bool(segments) and all(s['max_velocity_ratio'] <= 1.02 and s['max_acceleration_ratio'] <= 1.02 for s in segments)
        validation = {
            'home_end_check': home_check,
            'fk_reference_point': 'camera_optical origin; Jacobian rows [v/L; omega] in base frame',
            'jacobian_L_m': cfg['feasibility']['jacobian_L_m'],
            'thresholds': {k_: cfg['feasibility'][k_] for k_ in ('sigma_warn', 'sigma_reject', 'clearance_warn_m',
                                                                  'clearance_reject_m', 'joint_margin_warn_rad', 'fk_tol_m', 'fk_tol_rad')},
            'thresholds_status': 'simulation criteria, not ABB values',
            'singularity_threshold_basis': survey,
            'ik_budget': {'rolls': len(cfg['camera_orientation']['roll_candidates_deg']),
                          'analytic_scan_samples': cfg['feasibility']['analytic_scan_samples'],
                          'kdl_random_seeds_per_pose': cfg['feasibility']['kdl_random_seeds'],
                          'kdl_timeout_s': cfg['feasibility']['kdl_timeout_s'],
                          'max_solutions_per_view_in_graph': cfg['feasibility']['max_solutions_per_view'], **eval_stats},
            'phase_search': phase_tried,
            'sequence': seq_stats,
            'transitions_planned': transitions,
            'path_sampling': {'max_joint_step_rad': cfg['motion']['validation_max_joint_step_rad'],
                              'checks': ['joint bounds', 'collision (FCL, robot-world + self)', 'clearance world/self',
                                         'sigma_min scaled Jacobian at camera_optical', 'velocity/acceleration ratios at timed points'],
                              'limitation': 'discrete samples on linear interpolation between timed points; no continuous collision checking'},
            'time_parameterization': {'method': cfg['motion']['time_parameterization'],
                                      'velocity_scaling': cfg['motion']['velocity_scaling'],
                                      'acceleration_scaling': cfg['motion']['acceleration_scaling'],
                                      'limits_source': cfg['robot']['joint_limits_file'] + ' (accelerations assumed)',
                                      'rest_at_captures': True},
            'segments': [{kk: vv for kk, vv in s.items() if kk not in ('points', 'attempts')} for s in segments],
            'worst': {'min_sigma_scaled': min((s['min_sigma_scaled'] for s in segments), default=None),
                      'min_clearance_m': min((s['min_clearance_m'] for s in segments), default=None),
                      'min_self_clearance_m': min((s['min_self_clearance_m'] for s in segments), default=None),
                      'max_velocity_ratio': max((s['max_velocity_ratio'] for s in segments), default=None),
                      'max_acceleration_ratio': max((s['max_acceleration_ratio'] for s in segments), default=None)},
            'dynamics': 'estimated masses/inertias, assumed torque limits and PD gains; see generated/sources.json',
        }
        write_json(out / 'validation.json', validation)
        status_counts = {}
        for vw in views:
            status_counts[vw['status']] = status_counts.get(vw['status'], 0) + 1
        warn_counts = {}
        for vw in views:
            for w_ in vw['warnings']:
                warn_counts[w_] = warn_counts.get(w_, 0) + 1
        summary.update({
            'status': 'planned', 'stage': 'D', 'config': args.config, 'overrides': args.set,
            'radius_m': cfg['hemisphere']['radius_m'], 'mode': cfg['hemisphere']['mode'],
            'rings': [{'index': r.index, 'alpha_deg': math.degrees(r.alpha), 'r_m': r.radius, 'h_m': r.height,
                       'n_points': r.n_points, 'arc_step_m': r.arc_step,
                       'plannable': sum(v['plannable'] for v in views if v['ring'] == r.index),
                       'planned': sum(v['status'] == 'accepted' for v in views if v['ring'] == r.index),
                       'phase_fraction_used': next((v['phase_fraction'] for v in views if v['ring'] == r.index), 0.0)}
                      for r in rings],
            'counts': {'requested': n_req, 'kinematically_reachable_and_plannable': reach, 'planned_captures': planned,
                       'executed_captures': None, 'status': status_counts, 'warnings': warn_counts},
            'planned_timing_s': timing,
            'geometry_valid': planned == n_req and not any(v['optical_reasons'] for v in views),
            'trajectory_valid': bool(segments) and segs_ok,
            'coverage_target_met': cov['target_met'],
            'coverage_planned_top_ge_min_views': top_frac,
            'planning_wall_s': time.time() - t_start,
        })
        if planned < n_req:
            summary['warnings'].append(f'strict_rings: {n_req - planned}/{n_req} requested views not planned (see candidate_views.csv)')
        planned_opt = {}
        for vw in views:
            if vw['status'] == 'accepted':
                for x in vw['optical_reasons']:
                    planned_opt[x] = planned_opt.get(x, 0) + 1
        summary['counts']['planned_with_optical_issue'] = planned_opt
        summary['counts']['planned_optically_valid'] = sum(1 for vw in views if vw['status'] == 'accepted' and not vw['optical_reasons'])
        for x, k_ in planned_opt.items():
            summary['warnings'].append(f"{k_} planned views flagged {x} for camera profile {cfg['camera']['profile']} "
                                       f"(range {cfg['camera']['range_recommended_m']} m, max incidence {cfg['coverage']['max_incidence_deg']} deg)")
        write_json(out / 'manifest.json', {
            'run_id': run_id, 'created_utc': stamp, 'config_path': args.config, 'config_sha256': cfg['_source_sha256'],
            'config_resolved_sha256': C.config_hash(cfg), 'seed': cfg['run']['seed'], 'git_commit': git_rev(),
            'model': {'urdf_sha256': sha(gen / 'abb_camera.urdf'), 'srdf_sha256': sha(gen / 'abb_camera.srdf'),
                      'mjcf_sha256': sha(gen / 'abb_camera_scene.xml'),
                      'source_urdf': str(C.ABB_ROOT / cfg['robot']['source_urdf']),
                      'sources_json': json.loads((C.ABB_ROOT / 'generated/sources.json').read_text())
                      if (C.ABB_ROOT / 'generated/sources.json').exists() else None},
            'software': {'python': platform.python_version(), 'numpy': np.__version__, 'ros_distro': 'jazzy',
                         'moveit_core': subprocess.run(['dpkg-query', '-W', '-f=${Version}', 'ros-jazzy-moveit-core'],
                                                       capture_output=True, text=True).stdout,
                         'mujoco': __import__('mujoco').__version__},
            'camera_profile': cfg['camera']['profile'], 'camera_status': cfg['camera']['status']})
        report.plots(out, cfg, views, segments, samples, cnt_plan)
        write_json(out / 'summary.json', summary)
        print(json.dumps({k_: summary[k_] for k_ in ('run_id', 'status', 'counts', 'planned_timing_s',
                                                      'coverage_planned_top_ge_min_views', 'trajectory_valid')}, indent=1))
        print(f'OUTPUT {out}')
        return 0
    except Exception as e:  # leave a structured diagnosis, never a stale success
        summary['status'] = 'failed'
        summary['errors'].append(f'{type(e).__name__}: {e}')
        summary['traceback'] = traceback.format_exc()
        write_json(out / 'summary.json', summary)
        print(summary['traceback'], file=sys.stderr)
        print(f'OUTPUT {out}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
