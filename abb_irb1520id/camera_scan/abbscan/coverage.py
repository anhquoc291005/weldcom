"""Geometric visibility/coverage of the workpiece surfaces (area-weighted samples).

Checks per (sample, view): in front of the camera, inside the FOV with an image margin, depth inside the
camera range, incidence angle, and ray occlusion by static boxes (table, workpiece, obstacles).
Not evaluated: robot self-occlusion, projector visibility, reflectance, focus, SNR, reconstruction quality.
"""
from __future__ import annotations

import math

import numpy as np

from .config import boxes


def fov_tangents(cfg):
    w, h = cfg['camera']['fov_m_at_0_6m']
    return (w / 2) / 0.6, (h / 2) / 0.6


def surface_samples(cfg):
    """Return dict(points Nx3, normals Nx3, area N, face list) for the workpiece box faces.

    The bottom face rests on the table and is EXCLUDED by definition (reported separately), never
    counted as observed. Sample spacing <= coverage.sample_spacing_m, cell centres, area weights.
    """
    spacing = float(cfg['coverage']['sample_spacing_m'])
    wp = cfg['scene']['workpiece']
    from .config import transform
    T = transform(wp['center_m'], wp.get('rpy_rad', [0, 0, 0]))
    sx, sy, sz = (float(v) for v in wp['size_m'])
    faces = {'top': (2, +1), 'side_+x': (0, +1), 'side_-x': (0, -1), 'side_+y': (1, +1), 'side_-y': (1, -1)}
    if cfg['coverage'].get('target') == 'top_only':
        faces = {'top': faces['top']}
    size = np.array([sx, sy, sz])
    P, N, A, F = [], [], [], []
    for name, (axis, sign) in faces.items():
        others = [a for a in range(3) if a != axis]
        n1, n2 = (max(1, math.ceil(size[a] / spacing - 1e-9)) for a in others)
        g1 = (np.arange(n1) + 0.5) / n1 - 0.5
        g2 = (np.arange(n2) + 0.5) / n2 - 0.5
        for a in g1:
            for b in g2:
                local = np.zeros(3)
                local[axis] = sign * size[axis] / 2
                local[others[0]] = a * size[others[0]]
                local[others[1]] = b * size[others[1]]
                normal = np.zeros(3)
                normal[axis] = sign
                P.append(T[:3, :3] @ local + T[:3, 3])
                N.append(T[:3, :3] @ normal)
                A.append(size[others[0]] * size[others[1]] / (n1 * n2))
                F.append(name)
    return {'points': np.array(P), 'normals': np.array(N), 'area': np.array(A), 'face': np.array(F),
            'excluded': {'bottom': 'rests on the table; not observable from the upper hemisphere (excluded from target by definition)'}}


def _segment_hits_box(p0, p1, T, size, eps=1e-9):
    """Vectorised slab test: does segment p0->p1 (Nx3) intersect the box? Returns bool N."""
    Rt = T[:3, :3].T
    a = (p0 - T[:3, 3]) @ Rt.T
    b = (p1 - T[:3, 3]) @ Rt.T
    d = b - a
    half = size / 2
    tmin = np.zeros(len(a))
    tmax = np.ones(len(a))
    for k in range(3):
        dk = d[:, k]
        small = np.abs(dk) < eps
        inside = (np.abs(a[:, k]) <= half[k])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (-half[k] - a[:, k]) / dk
            t2 = (half[k] - a[:, k]) / dk
        lo = np.where(small, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
        hi = np.where(small, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
        tmin = np.maximum(tmin, lo)
        tmax = np.minimum(tmax, hi)
    return tmin <= tmax


def visibility(cfg, T_cam, samples, extra_boxes=()):
    """Per-sample visibility masks for one camera pose (T_base_optical)."""
    P, Nrm = samples['points'], samples['normals']
    R, t = T_cam[:3, :3], T_cam[:3, 3]
    local = (P - t) @ R
    z = local[:, 2]
    tx, ty = fov_tangents(cfg)
    m = 1.0 - float(cfg['camera'].get('image_margin_fraction', 0.0))
    with np.errstate(divide='ignore', invalid='ignore'):
        in_fov = (z > 1e-6) & (np.abs(local[:, 0] / z) <= tx * m) & (np.abs(local[:, 1] / z) <= ty * m)
    near, far = cfg['camera']['range_recommended_m']
    in_range = (z >= near) & (z <= far)
    to_cam = t - P
    dist = np.linalg.norm(to_cam, axis=1)
    cosang = np.einsum('ij,ij->i', to_cam, Nrm) / np.maximum(dist, 1e-12)
    incidence_ok = cosang >= math.cos(math.radians(float(cfg['coverage']['max_incidence_deg'])))
    # Occlusion: segment from camera to a point 1 mm off the surface along its normal.
    start = np.repeat(t[None, :], len(P), axis=0)
    end = P + 1e-3 * Nrm
    occluded = np.zeros(len(P), bool)
    for name, T, size in list(boxes(cfg)) + list(extra_boxes):
        occluded |= _segment_hits_box(start, end, T, size)
    visible = in_fov & in_range & incidence_ok & ~occluded
    return {'visible': visible, 'in_fov': in_fov, 'in_range': in_range, 'incidence_ok': incidence_ok,
            'occluded': occluded, 'depth': z}


def aim_depth(cfg, T_cam):
    """Distance along the optical axis to the first static surface hit (plate/table/obstacle)."""
    t, zdir = T_cam[:3, 3], T_cam[:3, 2]
    best = np.inf
    for name, T, size in boxes(cfg):
        Rt = T[:3, :3].T
        a = Rt @ (t - T[:3, 3])
        d = Rt @ zdir
        tmin, tmax = 0.0, np.inf
        for k in range(3):
            if abs(d[k]) < 1e-12:
                if abs(a[k]) > size[k] / 2:
                    tmin, tmax = 1, 0
                continue
            t1, t2 = (-size[k] / 2 - a[k]) / d[k], (size[k] / 2 - a[k]) / d[k]
            tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
        if tmin <= tmax:
            best = min(best, tmin)
    return best


def summarize(cfg, samples, counts, label):
    """Area-weighted coverage per face for visibility counts (N samples)."""
    area = samples['area']
    k = int(cfg['coverage']['min_views'])
    out = {'label': label, 'min_views_required': k, 'faces': {}}
    for face in sorted(set(samples['face'])):
        sel = samples['face'] == face
        A = area[sel].sum()
        out['faces'][face] = {
            'area_m2': float(A), 'samples': int(sel.sum()),
            'fraction_ge1': float(area[sel & (counts >= 1)].sum() / A),
            f'fraction_ge{k}': float(area[sel & (counts >= k)].sum() / A),
            'fraction_unseen': float(area[sel & (counts == 0)].sum() / A)}
    A = area.sum()
    out['all_target_faces'] = {'area_m2': float(A), 'fraction_ge1': float(area[counts >= 1].sum() / A),
                               f'fraction_ge{k}': float(area[counts >= k].sum() / A)}
    return out
