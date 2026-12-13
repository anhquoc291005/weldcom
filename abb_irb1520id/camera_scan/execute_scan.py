#!/usr/bin/env python3
"""Stage E: execute a planned scan through ROS 2 and record stop-and-capture events.

Path of every command:  plan (MoveIt) -> [move_group /execute_trajectory] -> FollowJointTrajectory
-> joint_trajectory_controller (ros2_control) -> hardware plugin (MuJoCo mj_step now, ABB driver later)
-> joint_state_broadcaster /joint_states (MEASURED) -> this node.

Stop-and-capture protocol per view:
  send segment -> controller reports success -> wait until |q-q_target| and |dq| stay inside tolerances for
  settle_window_s (timeout -> settle_timeout, no capture) -> publish capture_ready(view_id) -> acquisition
  (SIMULATED timer, or an external ack topic with timeout) -> publish acquisition_done(view_id) -> next segment.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parent))
from abbscan import config as C, coverage, geometry, ik, report  # noqa: E402
from abbscan.capture import CaptureStateMachine  # noqa: E402


def dur(t):
    s, ns = divmod(int(round(t * 1e9)), 10**9)
    return Duration(sec=s, nanosec=ns)


class Executor(Node):
    def __init__(self, names, mode):
        super().__init__('abb_camera_scan_executor')
        self.names = names
        self.lock = threading.Lock()
        self.q = None
        self.dq = None
        self.stamp = None
        self.log = []
        self.create_subscription(JointState, '/joint_states', self.on_js, 100)
        self.ready_pub = self.create_publisher(String, '/camera_scan/capture_ready', 10)
        self.done_pub = self.create_publisher(String, '/camera_scan/acquisition_done', 10)
        self.ack = {}
        self.create_subscription(String, '/camera_scan/acquisition_ack', self.on_ack, 10)
        self.mode = mode
        if mode == 'moveit':
            from moveit_msgs.action import ExecuteTrajectory
            self.ExecuteTrajectory = ExecuteTrajectory
            self.client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        else:
            self.client = ActionClient(self, FollowJointTrajectory, '/joint_trajectory_controller/follow_joint_trajectory')

    def on_js(self, msg):
        if set(self.names) - set(msg.name):
            return
        idx = [msg.name.index(n) for n in self.names]
        q = np.array([msg.position[i] for i in idx])
        dq = np.array([msg.velocity[i] for i in idx]) if msg.velocity else np.zeros(len(idx))
        t = time.monotonic()
        with self.lock:
            self.q, self.dq, self.stamp = q, dq, t
            self.log.append((t, q, dq))

    def on_ack(self, msg):
        try:
            self.ack[json.loads(msg.data)['view_id']] = time.monotonic()
        except (ValueError, KeyError):
            pass

    def apply_scene(self, cfg, timeout):
        """Give move_group the same static boxes as the offline planner (table, plate, obstacles)."""
        from moveit_msgs.msg import CollisionObject, PlanningScene
        from moveit_msgs.srv import ApplyPlanningScene
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        cli = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('move_group /apply_planning_scene not available')
        scene = PlanningScene(is_diff=True)
        for name, T, size in C.boxes(cfg):
            q = geometry.quat_xyzw(T[:3, :3])
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(x) for x in T[:3, 3])
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(x) for x in q)
            obj = CollisionObject(id=name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'world'
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(x) for x in size])]
            obj.primitive_poses = [pose]
            scene.world.collision_objects.append(obj)
        fut = cli.call_async(ApplyPlanningScene.Request(scene=scene))
        if not _wait(fut, timeout) or not fut.result().success:
            raise RuntimeError('apply_planning_scene failed')

    def state(self):
        with self.lock:
            return self.stamp, None if self.q is None else self.q.copy(), None if self.dq is None else self.dq.copy()

    def send(self, seg, timeout):
        jt = JointTrajectory()
        jt.joint_names = list(self.names)
        for p in seg['points']:
            jt.points.append(JointTrajectoryPoint(positions=list(p['q']), velocities=list(p['dq']),
                                                  accelerations=list(p['ddq']), time_from_start=dur(p['t'])))
        if self.mode == 'moveit':
            from moveit_msgs.msg import RobotTrajectory
            goal = self.ExecuteTrajectory.Goal(trajectory=RobotTrajectory(joint_trajectory=jt))
        else:
            goal = FollowJointTrajectory.Goal(trajectory=jt, goal_time_tolerance=dur(1.0))
        fut = self.client.send_goal_async(goal)
        if not _wait(fut, timeout):
            return False, 'goal send timeout'
        gh = fut.result()
        if not gh.accepted:
            return False, 'goal rejected'
        rf = gh.get_result_async()
        if not _wait(rf, seg['duration_s'] + timeout):
            return False, 'result timeout'
        res = rf.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            return False, f'status {res.status}'
        if self.mode == 'moveit':
            code = res.result.error_code.val
            return code == 1, f'moveit error_code {code}'
        return res.result.error_code == 0, f'FollowJointTrajectory error_code {res.result.error_code} {res.result.error_string}'


def _wait(fut, timeout):
    t0 = time.monotonic()
    while not fut.done():
        if time.monotonic() - t0 > timeout:
            return False
        time.sleep(0.002)
    return True


def run(args):
    run_dir = Path(args.run_dir)
    plan = json.loads((run_dir / 'plan_segments.json').read_text())
    cfg = C.load(args.config) if args.config else C.load(json.loads((run_dir / 'manifest.json').read_text())['config_path'])
    for item in json.loads((run_dir / 'summary.json').read_text()).get('overrides', []):
        k, v = item.split('=', 1)
        cfg = C.override(cfg, k, v)
    m = cfg['motion']
    names = plan['joint_names']
    robot = ik.camera_robot(cfg)
    rclpy.init()
    node = Executor(names, args.mode)
    ex = MultiThreadedExecutor(2)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    events, waypoints, seg_log = [], [], []
    t_motion = t_settle = t_acq = 0.0
    status = 'completed'
    t_run0 = None
    try:
        if not node.client.wait_for_server(timeout_sec=args.timeout):
            raise RuntimeError(f'action server not available ({args.mode})')
        if args.mode == 'moveit':
            node.apply_scene(cfg, args.timeout)
        t0 = time.monotonic()
        while node.state()[1] is None:
            if time.monotonic() - t0 > args.timeout:
                raise RuntimeError('no /joint_states')
            time.sleep(0.01)
        q0 = node.state()[1]
        if np.max(np.abs(q0 - np.array(plan['segments'][0]['points'][0]['q']))) > 0.01:
            raise RuntimeError(f'measured start {q0} does not match plan start')
        t_run0 = time.monotonic()
        for seg in plan['segments']:
            ts = time.monotonic()
            ok, why = node.send(seg, args.timeout)
            te = time.monotonic()
            t_motion += te - ts
            seg_log.append({'segment_id': seg['segment_id'], 'phase': seg['phase'], 'planner': seg['planner'],
                            't_send_s': ts - t_run0, 't_done_s': te - t_run0, 'planned_duration_s': seg['duration_s'],
                            'ok': ok, 'result': why})
            if not ok:
                status = 'segment_failed'
                print(f"segment {seg['segment_id']} FAILED: {why}", flush=True)
                break
            if 'capture' not in seg:
                continue
            cap = seg['capture']
            vid = cap['view_id']
            sm = CaptureStateMachine(cap['q_target'], m['settle_q_tol_rad'], m['settle_dq_tol_rad_s'],
                                     m['settle_window_s'], m['settle_timeout_s'])
            st = 'settling'
            while st == 'settling':
                t, q, dq = node.state()
                st = sm.update(t, q, dq)
                time.sleep(0.002)
            t_ready = time.monotonic()
            t_settle += t_ready - te
            ev = {'view_id': vid, 'capture_index': cap['capture_index'], 'segment_id': seg['segment_id'],
                  't_arrive_s': te - t_run0, 't_ready_s': None, 't_trigger_s': None, 't_done_s': None,
                  'settle_s': t_ready - te, 'result': st, 'acquisition_mode': args.acquisition}
            if st != 'ready':
                ev['result'] = st   # settle_timeout: no capture_ready, no fake image
                events.append(ev)
                print(f'{vid}: {st}', flush=True)
                continue
            _, q_trig, dq_trig = node.state()
            msg = {'view_id': vid, 'capture_index': cap['capture_index'], 'stamp_s': t_ready - t_run0}
            node.ready_pub.publish(String(data=json.dumps(msg)))
            ev['t_ready_s'] = ev['t_trigger_s'] = t_ready - t_run0
            # Acquisition: SIMULATED timer (label) or external acknowledgement with timeout.
            moved = 0.0
            result = 'acquired_simulated_timer' if args.acquisition == 'timer' else 'acquisition_timeout'
            while True:
                _, q, _ = node.state()
                moved = max(moved, float(np.max(np.abs(q - q_trig))))
                el = time.monotonic() - t_ready
                if args.acquisition == 'timer' and el >= m['acquisition_time_s']:
                    break
                if args.acquisition == 'external' and vid in node.ack:
                    result = 'acquired_external_ack'
                    break
                if el >= m['acquisition_timeout_s']:
                    break
                time.sleep(0.002)
            if moved > m['max_motion_during_acquisition_rad']:
                result = 'motion_during_acquisition'
            t_done = time.monotonic()
            t_acq += t_done - t_ready
            _, q_done, _ = node.state()
            ev.update(t_done_s=t_done - t_run0, acquisition_s=t_done - t_ready, result=result,
                      max_motion_during_acquisition_rad=moved)
            if result.startswith('acquired'):
                node.done_pub.publish(String(data=json.dumps({**msg, 'stamp_s': t_done - t_run0, 'result': result})))
            T_meas = robot.fk(q_trig)
            T_tgt = robot.fk(np.array(cap['q_target']))
            ev.update(position_error_m=float(np.linalg.norm(T_meas[:3, 3] - T_tgt[:3, 3])),
                      orientation_error_rad=float(np.arccos(np.clip((np.trace(T_tgt[:3, :3].T @ T_meas[:3, :3]) - 1) / 2, -1, 1))),
                      q_error_max_rad=float(np.max(np.abs(q_trig - np.array(cap['q_target'])))))
            events.append(ev)
            waypoints.append({'view_id': vid, 'capture_index': cap['capture_index'], 'result': result,
                              'q_target_rad': cap['q_target'], 'q_measured_at_trigger_rad': q_trig.tolist(),
                              'dq_measured_at_trigger_rad_s': dq_trig.tolist(), 'q_measured_at_done_rad': q_done.tolist(),
                              'T_base_camera_target': geometry.pose_dict(T_tgt), 'T_base_camera_measured': geometry.pose_dict(T_meas),
                              't_trigger_s': ev['t_trigger_s'], 't_done_s': ev['t_done_s'], 'roll_rad': cap['roll_rad'],
                              'camera': {'profile': cfg['camera']['profile'], 'status': cfg['camera']['status'],
                                         'fov_m_at_0_6m': cfg['camera']['fov_m_at_0_6m'],
                                         'range_recommended_m': cfg['camera']['range_recommended_m'],
                                         'T_flange_camera': C.T_flange_camera(cfg).tolist(),
                                         'calibration_status': cfg['camera']['calibration_status']}})
            print(f"{vid}: {result} settle {ev['settle_s']:.2f}s pos err {ev['position_error_m']*1000:.3f} mm", flush=True)
        t_total = time.monotonic() - t_run0
    except Exception as e:
        status = f'failed: {e}'
        t_total = None
        print(status, file=sys.stderr, flush=True)
    finally:
        time.sleep(0.2)
        with node.lock:
            log = list(node.log)
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    out = run_dir
    with open(out / 'capture_events.csv', 'w', newline='') as fh:
        keys = ['view_id', 'capture_index', 'segment_id', 'result', 't_arrive_s', 't_ready_s', 't_trigger_s', 't_done_s',
                'settle_s', 'acquisition_s', 'acquisition_mode', 'position_error_m', 'orientation_error_rad',
                'q_error_max_rad', 'max_motion_during_acquisition_rad']
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction='ignore')
        w.writeheader()
        for ev in events:
            w.writerow(ev)
    (out / 'capture_waypoints.json').write_text(json.dumps({
        'time_base': 'seconds since execution start (ROS node monotonic clock; hardware plugin steps MuJoCo in real time)',
        'quaternion_order': 'qx,qy,qz,qw', 'acquisition': 'SIMULATED timer' if args.acquisition == 'timer' else 'external ack',
        'waypoints': waypoints}, indent=1))
    if log:
        tl = np.array([x[0] for x in log]) - (t_run0 if t_run0 is not None else log[0][0])
        with open(out / 'measured_joint_states.csv', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['time_s'] + [f'{n}_q_rad' for n in names] + [f'{n}_dq_rad_s' for n in names])
            for t, (_, q, dq) in zip(tl, log):
                w.writerow([f'{t:.4f}', *[f'{x:.8f}' for x in q], *[f'{x:.8f}' for x in dq]])
    captured = [e for e in events if str(e['result']).startswith('acquired')]
    exe = {'mode': args.mode, 'acquisition': args.acquisition, 'status': status, 'segments': seg_log,
           'executed_captures': len(captured), 'planned_captures': sum('capture' in s for s in plan['segments']),
           'failed_captures': [e for e in events if not str(e['result']).startswith('acquired')],
           'timing_s': {'total': t_total, 'motion': t_motion, 'settle': t_settle, 'acquisition': t_acq},
           'max_capture_position_error_m': max((e['position_error_m'] for e in captured), default=None),
           'max_capture_orientation_error_rad': max((e['orientation_error_rad'] for e in captured), default=None),
           'joint_state_samples': len(log),
           'returned_home': bool(status == 'completed' and log and
                                 np.max(np.abs(log[-1][1] - np.array(plan['end_q_rad']))) < 0.01)}
    hw = Path(args.hw_report) if args.hw_report else None
    (out / 'execution_summary.json').write_text(json.dumps(exe, indent=1))
    finalize(cfg, out, exe, hw)
    print(json.dumps({k: exe[k] for k in ('status', 'executed_captures', 'planned_captures', 'timing_s', 'returned_home')}, indent=1))
    return 0 if status == 'completed' and len(captured) == exe['planned_captures'] else 1


def finalize(cfg, out, exe, hw_report=None):
    """Recompute coverage from MEASURED capture poses and update summary/plots."""
    summary = json.loads((out / 'summary.json').read_text())
    wps = json.loads((out / 'capture_waypoints.json').read_text())['waypoints']
    samples = coverage.surface_samples(cfg)
    cnt = np.zeros(len(samples['points']), int)
    for w in wps:
        if w['result'].startswith('acquired'):
            cnt += coverage.visibility(cfg, np.array(w['T_base_camera_measured']['matrix']), samples)['visible']
    cov = json.loads((out / 'coverage.json').read_text())
    cov['executed'] = coverage.summarize(cfg, samples, cnt, 'executed captures (measured joint states, MuJoCo)')
    k = cfg['coverage']['min_views']
    top = cov['executed']['faces'].get('top', {}).get(f'fraction_ge{k}', 0.0)
    cov['target_met_executed'] = bool(top >= cfg['coverage']['target_fraction_top'])
    (out / 'coverage.json').write_text(json.dumps(cov, indent=2))
    hw = json.loads(hw_report.read_text()) if hw_report and hw_report.exists() else None
    summary['counts']['executed_captures'] = exe['executed_captures']
    summary['execution'] = {'status': exe['status'], 'mode': exe['mode'], 'acquisition': exe['acquisition'],
                            'timing_s': exe['timing_s'], 'returned_home': exe['returned_home'],
                            'max_capture_position_error_m': exe['max_capture_position_error_m'],
                            'max_capture_orientation_error_rad': exe['max_capture_orientation_error_rad'],
                            'hardware_plugin_report': hw}
    summary['coverage_executed_top_ge_min_views'] = top
    summary['simulation_completed'] = bool(exe['status'] == 'completed' and exe['returned_home'] and
                                           exe['executed_captures'] == exe['planned_captures'] and
                                           (hw is None or hw['robot_contact_steps'] == 0))
    summary['coverage_target_met'] = cov['target_met_executed']
    summary['status'] = 'executed' if summary['simulation_completed'] else 'execution_incomplete'
    summary['hardware_validated'] = False
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    # plots with measured data
    try:
        plan = json.loads((out / 'plan_segments.json').read_text())
        segs = plan['segments']
        meas = np.loadtxt(out / 'measured_joint_states.csv', delimiter=',', skiprows=1)
        robot = ik.camera_robot(cfg)
        fkp = np.array([robot.fk(q)[:3, 3] for q in meas[::10, 1:7]])
        # tracking error: align each segment's reference with its send time
        err_t, err, lags = [], [], []
        for sl, seg in zip(exe['segments'], segs):
            tr = np.array([p['t'] for p in seg['points']])
            qr = np.array([p['q'] for p in seg['points']])
            sel = (meas[:, 0] >= sl['t_send_s']) & (meas[:, 0] <= sl['t_done_s'])
            if not sel.any():
                continue
            tm, qm = meas[sel, 0] - sl['t_send_s'], meas[sel, 1:7]
            best = None
            for lag in np.arange(0.0, 0.8, 0.002):   # controller/MoveIt start latency
                ref = np.column_stack([np.interp(tm - lag, tr, qr[:, j]) for j in range(6)])
                e = np.max(np.abs(ref - qm), axis=1)
                if best is None or e.max() < best[1].max():
                    best = (lag, e)
            lags.append(best[0])
            err_t += list(meas[sel, 0])
            err += list(best[1])
        views = []
        for row in csv.DictReader(open(out / 'candidate_views.csv')):
            if row['selected_phase_set'] != 'True':
                continue
            views.append({'view_id': row['view_id'], 'ring': int(row['ring']), 'index': int(row['index']),
                          'alpha_rad': np.radians(float(row['alpha_deg'])), 'phi_rad': np.radians(float(row['phi_deg'])),
                          'radius_m': float(row['R_m']), 'position_m': [float(row['x_m']), float(row['y_m']), float(row['z_m'])],
                          'status': row['status'],
                          'selected': {'roll_rad': np.radians(float(row['selected_roll_deg']))} if row['selected_roll_deg'] else None})
        report.plots(out, cfg, views, segs, samples, cnt, measured=(np.array(err_t), np.array(err)), fk=fkp)
        exe['max_tracking_error_rad'] = float(np.max(err)) if err else None
        exe['tracking_error_definition'] = ('max over joints |q_ref(t - lag) - q_measured(t)| during motion; lag = '
                                            'per-segment start latency (MoveIt/controller) found by search in [0, 0.8] s')
        exe['segment_start_latency_s'] = {'mean': float(np.mean(lags)), 'max': float(np.max(lags))} if lags else None
        (out / 'execution_summary.json').write_text(json.dumps(exe, indent=1))
        summary['execution'].update(max_tracking_error_rad=exe['max_tracking_error_rad'],
                                    segment_start_latency_s=exe['segment_start_latency_s'],
                                    tracking_error_definition=exe['tracking_error_definition'])
        (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    except Exception as e:  # plots are secondary; keep data
        print(f'plotting failed: {e}', file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run_dir')
    ap.add_argument('--config')
    ap.add_argument('--mode', choices=['moveit', 'direct'], default='moveit',
                    help='moveit: move_group /execute_trajectory; direct: FollowJointTrajectory to the controller')
    ap.add_argument('--acquisition', choices=['timer', 'external'], default='timer')
    ap.add_argument('--timeout', type=float, default=30.0)
    ap.add_argument('--hw-report')
    ap.add_argument('--finalize-only', action='store_true',
                    help='only merge the hardware report and recompute coverage/plots after the sim has shut down')
    args = ap.parse_args()
    if args.finalize_only:
        run_dir = Path(args.run_dir)
        cfg = C.load(args.config or json.loads((run_dir / 'manifest.json').read_text())['config_path'])
        for item in json.loads((run_dir / 'summary.json').read_text()).get('overrides', []):
            k, v = item.split('=', 1)
            cfg = C.override(cfg, k, v)
        exe = json.loads((run_dir / 'execution_summary.json').read_text())
        finalize(cfg, run_dir, exe, Path(args.hw_report) if args.hw_report else None)
        s = json.loads((run_dir / 'summary.json').read_text())
        print(json.dumps({k: s.get(k) for k in ('status', 'simulation_completed', 'coverage_target_met', 'counts')}, indent=1))
        sys.exit(0 if s['simulation_completed'] else 1)
    sys.exit(run(args))


if __name__ == '__main__':
    main()
