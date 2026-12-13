"""Load, validate and resolve the camera-scan configuration (SI units)."""
from __future__ import annotations

import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml

ABB_ROOT = Path(__file__).resolve().parents[2]      # .../abb_irb1520id
SCAN_ROOT = ABB_ROOT / 'camera_scan'
REPO_ROOT = ABB_ROOT.parent


class ConfigError(ValueError):
    pass


def _vec(value, n, name, positive=False):
    a = np.asarray(value, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ConfigError(f'{name}: expected {n} finite numbers, got {value!r}')
    if positive and np.any(a <= 0):
        raise ConfigError(f'{name}: values must be > 0')
    return a


def rpy_matrix(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    # URDF fixed-axis roll-pitch-yaw: R = Rz(y) Ry(p) Rx(r)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_matrix(rpy)
    T[:3, 3] = xyz
    return T


def load(path) -> dict:
    path = Path(path)
    cfg = yaml.safe_load(path.read_text())
    cfg['_source_path'] = str(path.resolve())
    cfg['_source_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
    validate(cfg)
    return cfg


def override(cfg: dict, dotted: str, value):
    """Apply 'hemisphere.radius_m=0.4' style overrides (value parsed as YAML)."""
    out = copy.deepcopy(cfg)
    node = out
    keys = dotted.split('.')
    for k in keys[:-1]:
        node = node.setdefault(k, {})
    node[keys[-1]] = yaml.safe_load(value) if isinstance(value, str) else value
    validate(out)
    return out


def validate(cfg: dict):
    h = cfg.get('hemisphere') or {}
    R = h.get('radius_m')
    if not isinstance(R, (int, float)) or not np.isfinite(R) or R <= 0:
        raise ConfigError('hemisphere.radius_m must be a positive finite number')
    s = h.get('max_arc_step_m')
    if not isinstance(s, (int, float)) or not np.isfinite(s) or s <= 0:
        raise ConfigError('hemisphere.max_arc_step_m must be > 0')
    nmin = h.get('min_points_per_ring')
    if not isinstance(nmin, int) or nmin < 2:
        raise ConfigError('hemisphere.min_points_per_ring must be an integer >= 2')
    if h.get('even_points', True) and nmin % 2:
        raise ConfigError('hemisphere.min_points_per_ring must be even when even_points=true')
    alphas = h.get('polar_angles_deg')
    if not alphas or any((not isinstance(a, (int, float))) or not (0 < a <= 90) for a in alphas):
        raise ConfigError('hemisphere.polar_angles_deg must be in (0, 90]; use include_pole for alpha=0')
    if len(set(alphas)) != len(alphas):
        raise ConfigError('hemisphere.polar_angles_deg contains duplicates')
    if h.get('mode', 'strict_rings') not in ('strict_rings', 'adaptive_views'):
        raise ConfigError('hemisphere.mode must be strict_rings or adaptive_views')
    for frac in h.get('phase_search_fractions', [0.0]):
        if not 0 <= frac < 1:
            raise ConfigError('phase_search_fractions must be in [0, 1)')
    sc = cfg.get('scene') or {}
    for key in ('table', 'workpiece'):
        if key not in sc:
            raise ConfigError(f'scene.{key} missing')
        _vec(sc[key]['center_m'], 3, f'scene.{key}.center_m')
        _vec(sc[key]['size_m'], 3, f'scene.{key}.size_m', positive=True)
        _vec(sc[key].get('rpy_rad', [0, 0, 0]), 3, f'scene.{key}.rpy_rad')
    cam = cfg.get('camera') or {}
    _vec(cam['fov_m_at_0_6m'], 2, 'camera.fov_m_at_0_6m', positive=True)
    rr = _vec(cam['range_recommended_m'], 2, 'camera.range_recommended_m', positive=True)
    if rr[0] >= rr[1]:
        raise ConfigError('camera.range_recommended_m must be [near, far] with near < far')
    _vec(cam['T_flange_camera']['xyz_m'], 3, 'camera.T_flange_camera.xyz_m')
    _vec(cam['T_flange_camera']['rpy_rad'], 3, 'camera.T_flange_camera.rpy_rad')
    o = cfg.get('camera_orientation') or {}
    if o.get('look_at', 'table_center') not in ('table_center', 'roi'):
        raise ConfigError('camera_orientation.look_at must be table_center or roi')
    if o.get('look_at') == 'roi':
        _vec(o.get('roi_point_m'), 3, 'camera_orientation.roi_point_m')
    if not o.get('roll_candidates_deg'):
        raise ConfigError('camera_orientation.roll_candidates_deg must not be empty')
    f = cfg.get('feasibility') or {}
    if not 0 < f['sigma_reject'] < f['sigma_warn']:
        raise ConfigError('feasibility: need 0 < sigma_reject < sigma_warn')
    if not 0 <= f['clearance_reject_m'] <= f['clearance_warn_m']:
        raise ConfigError('feasibility: need 0 <= clearance_reject_m <= clearance_warn_m')
    if f.get('optical_policy', 'warn') not in ('warn', 'reject'):
        raise ConfigError('feasibility.optical_policy must be warn or reject')
    q = _vec(cfg['robot']['home_q_rad'], 6, 'robot.home_q_rad')
    del q


def table_frame(cfg):
    """O, u, v, n of the TOP face of the table, from its pose and size (world = base_link)."""
    t = cfg['scene']['table']
    R = rpy_matrix(t.get('rpy_rad', [0, 0, 0]))
    n = R[:, 2]
    O = np.asarray(t['center_m'], float) + n * float(t['size_m'][2]) / 2
    return O, R[:, 0], R[:, 1], n


def look_at_point(cfg):
    o = cfg['camera_orientation']
    if o.get('look_at', 'table_center') == 'roi':
        return np.asarray(o['roi_point_m'], float)
    return table_frame(cfg)[0]


def T_flange_camera(cfg):
    m = cfg['camera']['T_flange_camera']
    return transform(m['xyz_m'], m['rpy_rad'])


def boxes(cfg):
    """Static boxes [(name, T_world_box, size)] used by coverage occlusion and MoveIt."""
    sc = cfg['scene']
    out = []
    for name in ('table', 'workpiece'):
        b = sc[name]
        out.append((name, transform(b['center_m'], b.get('rpy_rad', [0, 0, 0])), np.asarray(b['size_m'], float)))
    for ob in sc.get('obstacles') or []:
        out.append((ob['name'], transform(ob['center_m'], ob.get('rpy_rad', [0, 0, 0])), np.asarray(ob['size_m'], float)))
    return out


def resolved(cfg) -> dict:
    out = {k: v for k, v in cfg.items() if not k.startswith('_')}
    O, u, v, n = table_frame(cfg)
    out['resolved'] = {
        'units': {'length': 'm', 'angle': 'rad (inputs *_deg converted once)', 'time': 's'},
        'transform_convention': 'T_A_B maps coordinates in frame B to frame A',
        'quaternion_order': 'qx,qy,qz,qw',
        'world_frame': 'base_link (world_to_base is identity)',
        'hemisphere_center_O_m': O.tolist(), 'table_u': u.tolist(), 'table_v': v.tolist(), 'table_normal_n': n.tolist(),
        'look_at_Q_m': look_at_point(cfg).tolist(),
        'T_flange_camera': T_flange_camera(cfg).tolist(),
        'config_source': cfg.get('_source_path'), 'config_sha256': cfg.get('_source_sha256'),
        'assumptions': [
            'camera profile is a reference (Zivid 2+ MR60), not a selected device',
            'T_flange_camera, camera/mount mass are assumed, not hand-eye calibrated',
            'acceleration limits are simulation assumptions, not ABB data',
            'robot masses/inertias/torque limits are estimated (see generated/sources.json)',
            'workpiece is a solid plate proxy, not a real weld groove',
            'collision checking is sampled (discrete), not continuous',
        ],
    }
    return out


def config_hash(cfg) -> str:
    clean = {k: v for k, v in cfg.items() if not k.startswith('_')}
    return hashlib.sha256(json.dumps(clean, sort_keys=True, default=str).encode()).hexdigest()
