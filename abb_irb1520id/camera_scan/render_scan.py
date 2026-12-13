#!/usr/bin/env python3
"""Render images/GIF of an executed scan from MEASURED joint states (render-only replay, offscreen EGL).

    MUJOCO_GL=egl python abb_irb1520id/camera_scan/render_scan.py <run_dir> [--gif]

Robot motion in the images comes from measured_joint_states.csv (recorded from the ros2_control MuJoCo
hardware during execution); qpos is assigned here ONLY to draw those recorded states, not to simulate.
Candidate points are drawn with their computed status colours; the camera path is the FK of measured states.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from abbscan.report import STATUS_COLORS  # noqa: E402


def rgba(h, a=1.0):
    h = h.lstrip('#')
    return np.array([int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)] + [a], np.float32)


def add_sphere(scn, p, r, color):
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([r, r, r]), np.asarray(p, float), np.eye(3).flatten(), color)
    scn.ngeom += 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir')
    ap.add_argument('--gif', action='store_true')
    ap.add_argument('--frames', type=int, default=6)
    args = ap.parse_args()
    run = Path(args.run_dir)
    m = mujoco.MjModel.from_xml_path(str(run / 'generated/abb_camera_scene.xml'))
    d = mujoco.MjData(m)
    meas = np.loadtxt(run / 'measured_joint_states.csv', delimiter=',', skiprows=1)
    rows = [r for r in csv.DictReader(open(run / 'candidate_views.csv')) if r['selected_phase_set'] == 'True']
    events = {r['view_id']: r for r in csv.DictReader(open(run / 'capture_events.csv'))}
    W, H = 640, 480
    renderer = mujoco.Renderer(m, H, W)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.75, 0.0, 0.75]
    cam.distance, cam.azimuth, cam.elevation = 2.0, 210, -22
    path = []
    for q in meas[::25, 1:7]:
        d.qpos[:] = q
        mujoco.mj_kinematics(m, d)
        path.append(d.site('camera_optical').xpos.copy())

    def frame(i):
        d.qpos[:] = meas[i, 1:7]
        mujoco.mj_forward(m, d)
        renderer.update_scene(d, cam)
        scn = renderer.scene
        for r in rows:
            add_sphere(scn, [float(r['x_m']), float(r['y_m']), float(r['z_m'])], 0.007, rgba(STATUS_COLORS.get(r['status'], '#ff00ff')))
        t = meas[i, 0]
        for p in path[: max(1, int(np.searchsorted(meas[::25, 0], t)))]:
            add_sphere(scn, p, 0.003, np.array([0.1, 0.25, 0.6, 1], np.float32))
        return renderer.render().copy()

    idx = np.linspace(0, len(meas) - 1, args.frames).astype(int)
    imgs = [frame(i) for i in idx]
    try:
        from PIL import Image, ImageDraw
        tiles = []
        for i, img in zip(idx, imgs):
            im = Image.fromarray(img)
            ImageDraw.Draw(im).text((8, 8), f't = {meas[i, 0]:.1f} s (measured joint states)', fill=(255, 255, 255))
            tiles.append(im)
        cols = 3
        rows_n = (len(tiles) + cols - 1) // cols
        sheet = Image.new('RGB', (cols * W, rows_n * H))
        for k, im in enumerate(tiles):
            sheet.paste(im, ((k % cols) * W, (k // cols) * H))
        sheet.save(run / 'scan_render.png')
        if args.gif:
            gi = np.linspace(0, len(meas) - 1, 120).astype(int)
            fr = [Image.fromarray(frame(i)).resize((W // 2, H // 2)) for i in gi]
            fr[0].save(run / 'scan_render.gif', save_all=True, append_images=fr[1:], duration=80, loop=0)
    except ImportError:
        import matplotlib.pyplot as plt
        fig, axes = plt.subplots(2, 3, figsize=(15, 8))
        for ax, img, i in zip(axes.flat, imgs, idx):
            ax.imshow(img)
            ax.set_title(f't = {meas[i, 0]:.1f} s')
            ax.axis('off')
        fig.savefig(run / 'scan_render.png', dpi=90)
    captured = sum(1 for e in events.values() if e['result'].startswith('acquired'))
    print(f'rendered {len(imgs)} frames; {captured} captures recorded; {run / "scan_render.png"}')


if __name__ == '__main__':
    main()
