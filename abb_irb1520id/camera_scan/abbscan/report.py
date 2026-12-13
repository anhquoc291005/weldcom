"""Hand-off files and figures (CSV headers carry units; quaternions qx,qy,qz,qw)."""
from __future__ import annotations

import csv
import json
import math
import os

import numpy as np

os.environ.setdefault('MPLBACKEND', 'Agg')
os.environ.setdefault('MPLCONFIGDIR', '/tmp/abb_camera_scan_mpl')
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from . import geometry  # noqa: E402
from .config import table_frame  # noqa: E402

STATUS_COLORS = {'accepted': '#2a9d3c', 'transition_failed': '#e9a23b', 'collision': '#d62828',
                 'ik_search_failed': '#6c757d', 'near_singularity': '#8338ec', 'insufficient_clearance': '#f77f00',
                 'out_of_range': '#3a86ff', 'out_of_fov': '#3a86ff', 'occluded': '#3a86ff', 'joint_limit': '#000000',
                 'fk_mismatch': '#000000', 'not_selected_phase_set': '#cccccc'}


def _dump(path, data):
    path.write_text(json.dumps(data, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o)))


def write_candidates(out, cfg, views):
    with open(out / 'candidate_views.csv', 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['view_id', 'ring', 'index', 'alpha_deg', 'phi_deg', 'R_m', 'x_m', 'y_m', 'z_m', 'phase_fraction',
                    'selected_phase_set', 'status', 'kinematic_status', 'reasons', 'warnings', 'n_ik_solutions',
                    'n_usable_solutions', 'aim_depth_m', 'visible_samples', 'selected_roll_deg', 'capture_index'])
        for v in views:
            sel = v.get('selected')
            w.writerow([v['view_id'], v['ring'], v['index'], f"{math.degrees(v['alpha_rad']):.6f}",
                        f"{math.degrees(v['phi_rad']):.6f}", v['radius_m'], *[f'{x:.6f}' for x in v['position_m']],
                        v.get('phase_fraction', 0.0), v.get('selected_phase_set', False), v.get('status'),
                        v['kinematic_status'], ';'.join(v['kinematic_reasons'] + v['optical_reasons']),
                        ';'.join(v.get('warnings', [])), v['n_solutions'], v['n_usable'], f"{v['aim_depth_m']:.6f}",
                        v['visible_samples'], f"{math.degrees(sel['roll_rad']):.1f}" if sel else '',
                        sel['capture_index'] if sel else ''])


def write_ik(out, views):
    data = []
    for v in views:
        data.append({'view_id': v['view_id'], 'status': v.get('status'), 'variants': [
            {'roll_rad': var['roll_rad'], 'T_base_camera': var['T_base_camera'], 'T_base_flange': var['T_base_flange'],
             'analytic_verified': var['analytic_verified'], 'kdl_converged': var['kdl_converged'],
             'kdl_attempts': var['kdl_attempts'],
             'solutions': [{k: s[k] for k in ('q', 'source', 'within_bounds', 'collision', 'contact', 'clearance_m',
                                              'self_clearance_m', 'nearest_world', 'sigma_min_scaled', 'kappa_scaled',
                                              'joint_margin_rad', 'fk_position_error_m', 'fk_orientation_error_rad',
                                              'reject', 'warnings', 'usable')} for s in var['solutions']]}
            for var in v['variants']]})
    _dump(out / 'ik_candidates.json', {'units': 'rad, m', 'jacobian': 'scaled [v/L; omega] at camera_optical',
                                       'views': data})


def write_selected(out, cfg, segments, views):
    byid = {v['view_id']: v for v in views}
    sel = []
    for s in segments:
        if 'capture' not in s:
            continue
        c = s['capture']
        v = byid[c['view_id']]
        var = next(x for x in v['variants'] if abs(x['roll_rad'] - c['roll_rad']) < 1e-9)
        Tc, Tf = np.array(var['T_base_camera']), np.array(var['T_base_flange'])
        sel.append({'capture_index': c['capture_index'], 'view_id': c['view_id'], 'original_view_id': c['view_id'],
                    'replacement_of': None, 'ring': v['ring'], 'alpha_deg': math.degrees(v['alpha_rad']),
                    'phi_deg': math.degrees(v['phi_rad']), 'roll_deg': math.degrees(c['roll_rad']),
                    'q_rad': c['q_target'], 'T_base_camera': geometry.pose_dict(Tc), 'T_base_flange': geometry.pose_dict(Tf),
                    'warnings': v.get('warnings', []), 'segment_id': s['segment_id'], 'planner': s['planner'],
                    'planned_arrival_s': c['t_arrive_s']})
    _dump(out / 'selected_views.json', {'joint_names': cfg['robot']['joint_names'], 'quaternion_order': 'qx,qy,qz,qw',
                                        'frames': 'T_base_camera = camera_optical (x right, y down, z forward)',
                                        'views': sel})


def _box_edges(ax, T, size, color):
    h = np.asarray(size) / 2
    corners = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * h
    P = corners @ T[:3, :3].T + T[:3, 3]
    for i in range(8):
        for j in range(i + 1, 8):
            if np.sum(np.abs(corners[i] - corners[j]) > 1e-9) == 1:
                ax.plot(*zip(P[i], P[j]), color=color, lw=0.8)


def plots(out, cfg, views, segments, samples, counts, measured=None, fk=None):
    from .config import boxes
    O, u, v, n = table_frame(cfg)
    fig = plt.figure(figsize=(16, 8))
    ax = fig.add_subplot(1, 2, 1, projection='3d')
    for name, T, size in boxes(cfg):
        _box_edges(ax, T, size, '#555')
    R = cfg['hemisphere']['radius_m']
    for ring in geometry.rings(cfg):
        t = np.linspace(0, 2 * np.pi, 120)
        pts = ring.center + ring.radius * (np.cos(t)[:, None] * u + np.sin(t)[:, None] * v)
        ax.plot(*pts.T, color='#bbb', lw=0.6)
    ax.quiver(*O, *(n * R * 1.1), color='k', lw=1)
    ax.scatter(*O, color='k', s=20)
    for st in sorted(set(x.get('status') for x in views)):
        P = np.array([x['position_m'] for x in views if x.get('status') == st])
        ax.scatter(*P.T, s=22, color=STATUS_COLORS.get(st, 'm'), label=f'{st} ({len(P)})', depthshade=False)
    for x in views:
        if x.get('selected'):
            T = geometry.camera_pose(cfg, geometry.Candidate(x['view_id'], x['ring'], x['index'], x['alpha_rad'],
                                                             x['phi_rad'], x['radius_m'], np.array(x['position_m'])), x['selected']['roll_rad'])
            ax.quiver(*T[:3, 3], *(T[:3, 2] * 0.06), color='#2a9d3c', lw=0.6)
    if fk is not None and len(fk):
        ax.plot(*np.asarray(fk).T, color='#1d3557', lw=0.8, label='camera centre path (measured)' if measured else 'camera centre path (planned)')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.set_box_aspect((1, 1, 0.7))
    lim = 0.45
    ax.set_xlim(O[0] - lim, O[0] + lim); ax.set_ylim(O[1] - lim, O[1] + lim); ax.set_zlim(O[2] - 0.05, O[2] + 0.6)
    ax.legend(loc='upper left', fontsize=7)
    ax.set_title(f"Hemisphere R={R*1000:.0f} mm, O={np.round(O,3).tolist()} m — status per candidate")
    ax2 = fig.add_subplot(1, 2, 2)
    top = samples['face'] == 'top'
    sc = ax2.scatter(samples['points'][top, 0], samples['points'][top, 1], c=np.minimum(counts[top], 6), cmap='viridis',
                     s=10, marker='s', vmin=0, vmax=6)
    plt.colorbar(sc, ax=ax2, label='number of valid views (clipped at 6)')
    k = cfg['coverage']['min_views']
    A = samples['area'][top]
    frac = A[counts[top] >= k].sum() / A.sum()
    ax2.set_title(f'Top face coverage (planned): >= {k} views on {frac*100:.1f} % of area '
                  f'(denominator {A.sum()*1e4:.0f} cm²)')
    ax2.set_aspect('equal'); ax2.set_xlabel('x [m]'); ax2.set_ylabel('y [m]')
    fig.tight_layout()
    fig.savefig(out / 'overview.png', dpi=110)
    plt.close(fig)
    if not segments:
        return
    names = cfg['robot']['joint_names']
    t = np.concatenate([[s['t_start_s'] + p['t'] for p in s['points']] for s in segments])
    q = np.concatenate([[p['q'] for p in s['points']] for s in segments])
    dq = np.concatenate([[p['dq'] for p in s['points']] for s in segments])
    ddq = np.concatenate([[p['ddq'] for p in s['points']] for s in segments])
    caps = [s['capture']['t_arrive_s'] for s in segments if 'capture' in s]
    nrows = 5 if measured is not None else 4
    fig, axes = plt.subplots(nrows, 1, figsize=(15, 3.0 * nrows), sharex=True)
    for j, nm in enumerate(names):
        axes[0].plot(t, q[:, j], lw=0.9, label=nm)
        axes[1].plot(t, dq[:, j], lw=0.9)
        axes[2].plot(t, ddq[:, j], lw=0.9)
    axes[0].set_ylabel('q [rad]'); axes[1].set_ylabel('dq [rad/s]'); axes[2].set_ylabel('ddq [rad/s²]')
    axes[0].legend(ncol=6, fontsize=8)
    st = [(s['t_start_s'], s['t_start_s'] + s['duration_s'], s['min_sigma_scaled'], s['min_clearance_m']) for s in segments]
    for a, b, sg, cl in st:
        axes[3].hlines(sg, a, b, color='#8338ec', lw=2)
        axes[3].hlines(cl, a, b, color='#f77f00', lw=2)
    f = cfg['feasibility']
    axes[3].axhline(f['sigma_reject'], color='#8338ec', ls='--', lw=0.8, label=f"sigma_reject {f['sigma_reject']}")
    axes[3].axhline(f['sigma_warn'], color='#8338ec', ls=':', lw=0.8, label=f"sigma_warn {f['sigma_warn']}")
    axes[3].axhline(f['clearance_reject_m'], color='#f77f00', ls='--', lw=0.8, label=f"clearance_reject {f['clearance_reject_m']} m")
    axes[3].set_ylabel('per-segment minimum\nsigma (purple) / clearance m (orange)')
    axes[3].legend(fontsize=7, ncol=3)
    if measured is not None:
        tm, em = measured
        axes[4].semilogy(tm, np.maximum(em, 1e-7), lw=0.8)
        axes[4].set_ylabel('|q_ref - q_meas| max [rad]\n(MuJoCo, measured)')
    for ax in axes:
        for c in caps:
            ax.axvline(c, color='#2a9d3c', lw=0.4, alpha=0.6)
    axes[-1].set_xlabel('time [s] (green lines: arrival at capture poses)')
    fig.tight_layout()
    fig.savefig(out / 'trajectory_report.png', dpi=100)
    plt.close(fig)
