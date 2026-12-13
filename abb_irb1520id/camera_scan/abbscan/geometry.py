"""Hemisphere ring candidates and camera optical poses.

Conventions: optical frame x right, y down (image), z forward (viewing direction).
T_A_B maps coordinates in B to A. Quaternions are (qx, qy, qz, qw), qw >= 0.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .config import ConfigError, look_at_point, table_frame, T_flange_camera

_CEIL_EPS = 1e-9


def points_on_ring(r, s_max, n_min, even=True):
    """N = max(N_min_even, 2*ceil(pi*r/s_max)) (even) — guarded against ceil round-off."""
    if r < 0 or s_max <= 0:
        raise ConfigError('ring radius must be >= 0 and arc step > 0')
    if even:
        n = 2 * math.ceil(math.pi * r / s_max - _CEIL_EPS)
        if n_min % 2:
            raise ConfigError('N_min must be even')
    else:
        n = math.ceil(2 * math.pi * r / s_max - _CEIL_EPS)
    return max(n_min, n)


@dataclass
class Ring:
    index: int
    alpha: float
    radius: float          # r = R sin(alpha)
    height: float          # h = R cos(alpha)
    center: np.ndarray     # C = O + h n
    n_points: int
    phase: float
    arc_step: float        # 2 pi r / N


@dataclass
class Candidate:
    view_id: str
    ring: int
    index: int
    alpha: float
    phi: float
    radius_m: float
    position: np.ndarray
    extras: dict = field(default_factory=dict)


def rings(cfg, phase_override=None):
    h = cfg['hemisphere']
    O, u, v, n = table_frame(cfg)
    if not np.isclose(np.linalg.norm(n), 1.0, atol=1e-9) or abs(np.dot(u, v)) > 1e-9:
        raise ConfigError('table frame is not orthonormal')
    R = float(h['radius_m'])
    out = []
    phase_map = {float(k): float(vv) for k, vv in (h.get('ring_phase_deg') or {}).items()}
    for i, a_deg in enumerate(sorted(h['polar_angles_deg'])):
        a = math.radians(float(a_deg))   # single, explicit degree->radian conversion
        r, hh = R * math.sin(a), R * math.cos(a)
        N = points_on_ring(r, float(h['max_arc_step_m']), int(h['min_points_per_ring']), bool(h.get('even_points', True)))
        phase = math.radians(phase_map.get(float(a_deg), float(h.get('initial_phase_deg', 0.0))))
        if phase_override and i in phase_override:
            phase = phase_override[i]
        out.append(Ring(i, a, r, hh, O + hh * n, N, phase, 2 * math.pi * r / N))
    return out


def candidates(cfg, phase_override=None):
    O, u, v, n = table_frame(cfg)
    R = float(cfg['hemisphere']['radius_m'])
    result = []
    for ring in rings(cfg, phase_override):
        for j in range(ring.n_points):
            phi = ring.phase + 2 * math.pi * j / ring.n_points
            p = O + ring.height * n + ring.radius * (math.cos(phi) * u + math.sin(phi) * v)
            result.append(Candidate(f'r{ring.index}_p{j:02d}', ring.index, j, ring.alpha, phi, R, p))
    if cfg['hemisphere'].get('include_pole'):
        result.append(Candidate('pole', -1, 0, 0.0, 0.0, R, O + R * n, {'pole': True}))
    return result


def look_at_rotation(p, q, n, tangent_hint=None):
    """Rotation R_world_optical with +z towards q, image 'down' (+y) as close as possible to -n.

    Degenerate when (q-p) is parallel to n (camera on the axis): falls back to tangent_hint
    (or a fixed perpendicular) for +x so that there is no NaN and no arbitrary flip.
    """
    z = np.asarray(q, float) - np.asarray(p, float)
    d = np.linalg.norm(z)
    if d < 1e-9:
        raise ConfigError('camera position coincides with the look-at point')
    z /= d
    x = np.cross(-n, z)              # x = y_ref x z with y_ref = -n  -> right-handed, y close to -n
    if np.linalg.norm(x) < 1e-6:
        hint = tangent_hint if tangent_hint is not None else _perpendicular(n)
        x = hint - np.dot(hint, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def _perpendicular(n):
    a = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    a = a - np.dot(a, n) * n
    return a / np.linalg.norm(a)


def rot_z(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def camera_pose(cfg, cand: Candidate, roll):
    O, u, v, n = table_frame(cfg)
    Q = look_at_point(cfg)
    tangent = -math.sin(cand.phi) * u + math.cos(cand.phi) * v
    R = look_at_rotation(cand.position, Q, n, tangent) @ rot_z(roll)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = cand.position
    return T


def flange_target(cfg, T_base_camera):
    """T_base_flange = T_base_camera * inv(T_flange_camera)."""
    return T_base_camera @ np.linalg.inv(T_flange_camera(cfg))


def quat_xyzw(R):
    """Rotation matrix -> unit quaternion (qx,qy,qz,qw), canonical qw >= 0."""
    R = np.asarray(R, float)
    tr = np.trace(R)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def pose_dict(T):
    return {'position_m': T[:3, 3].tolist(), 'quaternion_xyzw': quat_xyzw(T[:3, :3]).tolist(), 'matrix': T.tolist()}
