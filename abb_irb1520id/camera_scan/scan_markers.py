#!/usr/bin/env python3
"""Publish RViz markers for a planned/executed scan run (hemisphere, rings, candidate status, frustums, path).

    python abb_irb1520id/camera_scan/scan_markers.py <run_dir> [--view VIEW_ID] [--no-frustums] [--no-failed]

Status colours are computed results from candidate_views.csv, never illustrative.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from abbscan import config as C, coverage, geometry  # noqa: E402
from abbscan.report import STATUS_COLORS  # noqa: E402


def rgb(h):
    h = h.lstrip('#')
    return [int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)]


def P(x):
    return Point(x=float(x[0]), y=float(x[1]), z=float(x[2]))


def build(cfg, run, args, stamp):
    ms = []
    O, u, v, n = C.table_frame(cfg)

    def mk(ns, typ, color, scale, a=1.0):
        m = Marker()
        m.header.frame_id = 'world'
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, len(ms), typ, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = (float(x) for x in scale)
        m.color.r, m.color.g, m.color.b = (float(x) for x in color)
        m.color.a = float(a)
        ms.append(m)
        return m

    for name, T, size in C.boxes(cfg):
        m = mk('scene', Marker.CUBE, (.3, .35, .4) if name == 'table' else (.4, .55, .65), size)
        m.pose.position = P(T[:3, 3])
        q = geometry.quat_xyzw(T[:3, :3])
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
    R = cfg['hemisphere']['radius_m']
    s = mk('hemisphere', Marker.SPHERE, (.6, .7, .9), (2 * R, 2 * R, 2 * R), 0.08)
    s.pose.position = P(O)
    a = mk('axis_n', Marker.ARROW, (0, 0, 0), (.004, .008, .01))
    a.points = [P(O), P(O + n * R * 1.15)]
    for ring in geometry.rings(cfg):
        m = mk('rings', Marker.LINE_STRIP, (.7, .7, .7), (.0015, 0, 0))
        t = np.linspace(0, 2 * np.pi, 97)
        m.points = [P(ring.center + ring.radius * (math.cos(x) * u + math.sin(x) * v)) for x in t]
        txt = mk('ring_labels', Marker.TEXT_VIEW_FACING, (1, 1, 1), (0, 0, .015))
        txt.pose.position = P(ring.center + ring.radius * u + 0.02 * n)
        txt.text = f'a={math.degrees(ring.alpha):.0f} r={ring.radius*1000:.0f} h={ring.height*1000:.0f} N={ring.n_points}'
    rows = [r for r in csv.DictReader(open(run / 'candidate_views.csv')) if r['selected_phase_set'] == 'True']
    for r in rows:
        if args.no_failed and r['status'] != 'accepted':
            continue
        p = [float(r['x_m']), float(r['y_m']), float(r['z_m'])]
        m = mk('candidates', Marker.SPHERE, rgb(STATUS_COLORS.get(r['status'], '#ff00ff')), (.012, .012, .012))
        m.pose.position = P(p)
        if args.labels or r['view_id'] == args.view:
            t = mk('labels', Marker.TEXT_VIEW_FACING, (1, 1, 1), (0, 0, .01))
            t.pose.position = P(np.array(p) + .015 * n)
            t.text = f"{r['view_id']} {r['status']}"
    sel = json.loads((run / 'selected_views.json').read_text())['views']
    tx, ty = coverage.fov_tangents(cfg)
    near, far = cfg['camera']['range_recommended_m']
    path = mk('camera_path', Marker.LINE_STRIP, (.1, .2, .4), (.002, 0, 0))
    path.points = [P(x['T_base_camera']['position_m']) for x in sel]
    if not args.no_frustums:
        for x in sel:
            if args.view and x['view_id'] != args.view:
                continue
            T = np.array(x['T_base_camera']['matrix'])
            m = mk('frustums', Marker.LINE_LIST, (.1, .8, .3) if not x['warnings'] or x['warnings'] == ['projector_visibility_not_evaluated'] else (.9, .6, .1), (.001, 0, 0))
            corners = []
            for d in (near, far if args.view else near):
                corners.append([T[:3, :3] @ np.array([sx * tx * d, sy * ty * d, d]) + T[:3, 3] for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))])
            for c in corners[0]:
                m.points += [P(T[:3, 3]), P(c)]
            for ring in corners:
                for i in range(4):
                    m.points += [P(ring[i]), P(ring[(i + 1) % 4])]
    return ms


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir')
    ap.add_argument('--view', help='highlight one view id (full frustum near/far)')
    ap.add_argument('--labels', action='store_true')
    ap.add_argument('--no-frustums', action='store_true')
    ap.add_argument('--no-failed', action='store_true')
    ap.add_argument('--once', action='store_true', help='publish once and exit (headless check)')
    args = ap.parse_args()
    run = Path(args.run_dir)
    cfg = C.load(json.loads((run / 'manifest.json').read_text())['config_path'])
    for item in json.loads((run / 'summary.json').read_text()).get('overrides', []):
        k, val = item.split('=', 1)
        cfg = C.override(cfg, k, val)
    rclpy.init()
    node = Node('abb_camera_scan_markers')
    pub = node.create_publisher(MarkerArray, '/camera_scan/markers', 1)
    msgs = build(cfg, run, args, node.get_clock().now().to_msg())
    print(f'{len(msgs)} markers')
    node.create_timer(1.0, lambda: pub.publish(MarkerArray(markers=msgs)))
    try:
        if args.once:
            rclpy.spin_once(node, timeout_sec=1.5)
        else:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
