"""Reproducible independent checks and plots; run after ../plan.sh and ../run.sh."""
import csv
import hashlib
import json
import time
from datetime import datetime
from zoneinfo import ZoneInfo

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from model import Robot, ROOT, A, D, ALPHA, OFFSET, DH_SIGN, pose_error

OUT = ROOT / 'results/kinematics'


def dump(name, data):
    (OUT / name).write_text(json.dumps(data, indent=2, ensure_ascii=False))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    robot = Robot()
    rng = np.random.default_rng(20261208)
    special = [np.zeros(6), robot.limits[:, 0], robot.limits[:, 1],
               np.deg2rad([10, 30, -60, 20, -70, 15]),
               np.deg2rad([20, 30, -30, 40, 0, 35]),
               np.deg2rad([20, 30, -30, 40, 1e-6, 35])]
    qs = np.vstack([special, rng.uniform(robot.limits[:, 0], robot.limits[:, 1], (200, 6))])
    model = mujoco.MjModel.from_xml_path(str(ROOT/'generated/abb_scene.xml'))
    data = mujoco.MjData(model)
    qa = [int(model.joint(f'joint_{i}').qposadr[0]) for i in range(1, 7)]
    da = [int(model.joint(f'joint_{i}').dofadr[0]) for i in range(1, 7)]
    tcp = model.site('tcp').id
    maxima = dict(dh_matrix=0., mujoco_position_m=0., mujoco_rotation=0.,
                  mujoco_jacobian=0., finite_difference_jacobian=0.,
                  dh_axis_direction=0., dh_axis_line_distance_m=0., ik_position_m=0., ik_angle_rad=0.)
    recovered, counts = 0, []
    for index, q in enumerate(qs):
        T, J, links = robot.fk_jacobian(q)
        frames = robot.dh_frames(q)
        maxima['dh_matrix'] = max(maxima['dh_matrix'], float(np.max(abs(robot.fk_dh(q)-T))))
        for i in range(6):
            joint_frame = links[i] @ robot.origins[i]
            axis = joint_frame[:3, :3] @ robot.axes[i]
            maxima['dh_axis_direction'] = max(maxima['dh_axis_direction'], float(np.linalg.norm(DH_SIGN[i]*frames[i][:3, 2]-axis)))
            maxima['dh_axis_line_distance_m'] = max(maxima['dh_axis_line_distance_m'], float(np.linalg.norm(np.cross(frames[i][:3, 3]-joint_frame[:3, 3], axis))))
        data.qpos[qa] = q
        mujoco.mj_forward(model, data)
        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, data, jp, jr, tcp)
        maxima['mujoco_position_m'] = max(maxima['mujoco_position_m'], float(np.linalg.norm(T[:3, 3]-data.site_xpos[tcp])))
        maxima['mujoco_rotation'] = max(maxima['mujoco_rotation'], float(np.max(abs(T[:3, :3]-data.site_xmat[tcp].reshape(3, 3)))))
        maxima['mujoco_jacobian'] = max(maxima['mujoco_jacobian'], float(np.max(abs(J-np.vstack([jp[:, da], jr[:, da]])))))
        for j in range(6):
            dq = np.zeros(6); dq[j] = 1e-6
            plus, minus = robot.fk(q+dq), robot.fk(q-dq)
            fd = np.r_[(plus[:3, 3]-minus[:3, 3])/2e-6,
                       Rotation.from_matrix(plus[:3, :3] @ minus[:3, :3].T).as_rotvec()/2e-6]
            maxima['finite_difference_jacobian'] = max(maxima['finite_difference_jacobian'], float(np.max(abs(fd-J[:, j]))))
        sols = robot.ik_semi_analytic(T)
        counts.append(len(sols))
        if sols:
            solution = robot.nearest(sols, q)
            e = pose_error(T, robot.fk(solution))
            maxima['ik_position_m'] = max(maxima['ik_position_m'], float(np.linalg.norm(e[:3])))
            maxima['ik_angle_rad'] = max(maxima['ik_angle_rad'], float(np.linalg.norm(e[3:])))
            recovered += 1
        if index % 50 == 0:
            print(f'Random/boundary checks {index}/{len(qs)}', flush=True)

    unreachable = np.eye(4); unreachable[0, 3] = 10.
    assert not robot.ik_semi_analytic(unreachable)
    try:
        robot.ik_numeric(unreachable, np.zeros(6), max_iterations=20)
    except ValueError:
        pass
    else:
        raise AssertionError('Unreachable target was accepted')
    bad = np.eye(4); bad[0, 0] = 2
    for method in [lambda: robot.ik_semi_analytic(bad), lambda: robot.ik_numeric(bad, np.zeros(6))]:
        try:
            method()
        except ValueError:
            pass
        else:
            raise AssertionError('Invalid rotation was accepted')

    trajectory = np.loadtxt(ROOT/'results/trajectory.csv', delimiter=',', skiprows=1)
    targets = np.loadtxt(ROOT/'generated/targets.csv', delimiter=',', skiprows=1)
    assert len(trajectory) == len(targets) and np.allclose(trajectory[:, 0], targets[:, 0])
    rows, analytic_q, numeric_q, target_poses = [], [], [], []
    previous_a = previous_n = trajectory[0, 1:7].copy()
    started = time.monotonic()
    for i, row in enumerate(targets):
        T = np.eye(4)
        T[:3, 3] = row[1:4]
        T[:3, :3] = Rotation.from_quat(row[4:8]).as_matrix()
        sols = robot.ik_semi_analytic(T, samples=180)
        sol = robot.nearest(sols, previous_a)
        num, iterations = robot.ik_numeric(T, previous_n)
        ea, en, ek = [pose_error(T, robot.fk(q)) for q in (sol, num, trajectory[i, 1:7])]
        rows.append([row[0], np.linalg.norm(ea[:3])*1000, np.linalg.norm(ea[3:]),
                     np.linalg.norm(en[:3])*1000, np.linalg.norm(en[3:]),
                     np.linalg.norm(ek[:3])*1000, np.linalg.norm(ek[3:]),
                     np.max(abs(sol-trajectory[i, 1:7]))*180/np.pi,
                     np.max(abs(sol-num))*180/np.pi, len(sols), iterations])
        analytic_q.append(sol); numeric_q.append(num); target_poses.append(T)
        previous_a, previous_n = sol, num
        if i % 500 == 0:
            print(f'Path IK {i}/{len(targets)}', flush=True)
    elapsed = time.monotonic()-started
    errors, analytic_q, numeric_q = map(np.asarray, (rows, analytic_q, numeric_q))
    np.savetxt(OUT/'ik_comparison.csv', errors, delimiter=',', comments='',
               header='time_s,analytic_mm,analytic_rad,numeric_mm,numeric_rad,kdl_mm,kdl_rad,analytic_kdl_deg,analytic_numeric_deg,candidates,numeric_iterations')
    for name, values in [('trajectory_semi_analytic.csv', analytic_q), ('trajectory_numeric.csv', numeric_q)]:
        np.savetxt(OUT/name, np.column_stack([targets[:, 0], values]), delimiter=',', comments='',
                   header='time_s,'+','.join(f'joint_{i}_rad' for i in range(1, 7)))
    path_report = {'points': len(targets), 'duration_s': float(targets[-1, 0]),
                   'max_semi_analytic_position_error_mm': float(errors[:, 1].max()),
                   'max_semi_analytic_orientation_error_rad': float(errors[:, 2].max()),
                   'max_numeric_position_error_mm': float(errors[:, 3].max()),
                   'max_kdl_position_error_mm': float(errors[:, 5].max()),
                   'max_semi_analytic_vs_kdl_deg': float(errors[:, 7].max()),
                   'max_semi_analytic_vs_numeric_deg': float(errors[:, 8].max()),
                   'max_semi_analytic_step_deg': float(np.rad2deg(np.max(abs(np.diff(analytic_q, axis=0))))),
                   'max_segment_velocity_rad_s': np.max(abs(np.diff(analytic_q, axis=0)/np.diff(targets[:, 0])[:, None]), axis=0).tolist(),
                   'both_ik_methods_wall_s': elapsed,
                   'collision_scope': 'Fresh MoveIt mesh collision checks apply to KDL trajectory; independent analytic/numeric CSVs are mathematical comparisons only.'}
    examples = []
    for label, i in zip('ABC', [0, len(targets)//2, len(targets)-1]):
        T, J, frames = robot.fk_jacobian(analytic_q[i])
        examples.append({'point': label, 'time_s': float(targets[i, 0]), 'target_m': targets[i, 1:4].tolist(),
                         'q_deg': np.rad2deg(analytic_q[i]).tolist(), 'T_base_flange': (frames[-1] @ robot.flange).tolist(),
                         'T_base_tcp': T.tolist(), 'J_tcp': J.tolist()})
    dump('examples.json', {'zero_tcp': robot.fk(np.zeros(6)).tolist(), 'ABC': examples})
    with (OUT/'standard_dh.csv').open('w') as f:
        writer = csv.writer(f); writer.writerow(['i', 'a_m', 'd_m', 'alpha_deg', 'theta_offset_deg', 'theta_sign'])
        writer.writerows(zip(range(1, 7), A, D, np.rad2deg(ALPHA), np.rad2deg(OFFSET), DH_SIGN))
    passed = (maxima['dh_matrix'] < 1e-12 and maxima['mujoco_position_m'] < 1e-12
              and maxima['mujoco_rotation'] < 1e-12 and maxima['mujoco_jacobian'] < 1e-12
              and maxima['dh_axis_direction'] < 1e-12 and maxima['dh_axis_line_distance_m'] < 1e-12
              and maxima['finite_difference_jacobian'] < 1e-7 and recovered == len(qs)
              and errors[:, 1].max() < 1e-5 and errors[:, 3].max() < 1e-5
              and errors[:, 2].max() < 1e-8 and errors[:, 4].max() < 1e-8
              and np.all(analytic_q >= robot.limits[:, 0]) and np.all(analytic_q <= robot.limits[:, 1])
              and np.all(np.array(path_report['max_segment_velocity_rad_s']) <=
                         [float(j.find('limit').get('velocity')) for j in robot.joints])
              and errors[:, 8].max() < 1e-5 and path_report['max_semi_analytic_step_deg'] < 1)
    report = {'passed': bool(passed), 'generated_at': datetime.now(ZoneInfo('Asia/Ho_Chi_Minh')).isoformat(),
              'urdf_sha256': hashlib.sha256((ROOT/'assets/IRB1520ID_4_150.urdf').read_bytes()).hexdigest(),
              'configurations': len(qs), 'reachable_ik_recovered': recovered,
              'candidate_count_range': [min(counts), max(counts)], 'max_errors': maxima,
              'unreachable_and_invalid_input_rejected': True, 'path': path_report,
              'limits': 'Finite scalar scan is not a completeness proof, especially at tangencies/singularities. No hardware validation.'}
    dump('validation.json', report)
    plot(robot, targets, trajectory, analytic_q, errors)
    print(json.dumps(report, indent=2), flush=True)
    if not passed:
        raise SystemExit('Independent validation failed')


def plot(robot, targets, trajectory, aq, errors):
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10})
    t = targets[:, 0]
    fig, axs = plt.subplots(3, 2, figsize=(11, 9), sharex=True)
    for i, ax in enumerate(axs.flat):
        ax.plot(t, np.rad2deg(trajectory[:, i+1]), label='MoveIt / KDL', lw=2)
        ax.plot(t, np.rad2deg(aq[:, i]), '--', label='IK bán giải tích', lw=1)
        ax.set_ylabel(f'q{i+1} (độ)'); ax.grid(alpha=.25)
    axs[0, 0].legend(); axs[-1, 0].set_xlabel('Thời gian (s)'); axs[-1, 1].set_xlabel('Thời gian (s)')
    fig.suptitle('ABB IRB 1520ID - Sáu góc khớp trên đường V'); fig.tight_layout()
    fig.savefig(OUT/'joint_angles.png', dpi=160); plt.close(fig)
    fig, axs = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    vel = np.gradient(aq, t, axis=0); acc = np.gradient(vel, t, axis=0)
    for i in range(6):
        axs[0].plot(t, np.rad2deg(vel[:, i]), label=f'q{i+1}')
        axs[1].plot(t, np.rad2deg(acc[:, i]))
    axs[0].set_ylabel('Vận tốc (độ/s)'); axs[1].set_ylabel('Gia tốc sai phân (độ/s²)')
    axs[1].set_xlabel('Thời gian (s)'); axs[0].legend(ncol=6)
    for ax in axs: ax.grid(alpha=.25)
    fig.tight_layout(); fig.savefig(OUT/'joint_rates.png', dpi=160); plt.close(fig)
    tracking = np.loadtxt(ROOT/'results/tracking.csv', delimiter=',', skiprows=1)
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.5))
    axs[0].plot(targets[:, 1]*1000, targets[:, 2]*1000, label='TCP đặt', lw=3)
    axs[0].plot(tracking[:, 25]*1000, tracking[:, 26]*1000, '--', label='MuJoCo đo')
    for name, i in zip('ABC', [0, len(t)//2, len(t)-1]):
        axs[0].annotate(name, targets[i, 1:3]*1000, xytext=(8, 5), textcoords='offset points')
    axs[0].set(xlabel='X (mm)', ylabel='Y (mm)', title='Hình chiếu đường TCP'); axs[0].axis('equal')
    axs[0].legend()
    for col, name in [(1, 'IK bán giải tích'), (3, 'IK số độc lập'), (5, 'MoveIt / KDL')]:
        axs[1].semilogy(t, np.maximum(errors[:, col], 1e-13), label=name)
    axs[1].semilogy(tracking[:, 0], tracking[:, 28]*1000, label='Bám đường MuJoCo')
    axs[1].set(xlabel='Thời gian (s)', ylabel='Sai số vị trí (mm)', title='Sai số tính toán và sai số bám')
    axs[1].legend()
    for ax in axs: ax.grid(alpha=.25)
    fig.tight_layout(); fig.savefig(OUT/'tcp_errors.png', dpi=160); plt.close(fig)
    fig = plt.figure(figsize=(11, 5))
    for panel, q in enumerate([np.zeros(6), aq[0]], 1):
        ax = fig.add_subplot(1, 2, panel, projection='3d')
        _, _, links = robot.fk_jacobian(q)
        points = np.array([F[:3, 3] for F in links]+[robot.fk(q)[:3, 3]])
        ax.plot(*points.T, 'o-', lw=4, color='#718597', label='Gốc link URDF')
        for i, F in enumerate(robot.dh_frames(q)):
            ax.scatter(*F[:3, 3], color='#d04b32', s=20)
            ax.quiver(*F[:3, 3], *F[:3, 2], length=.13, color='#147ac0')
            ax.text(*F[:3, 3], f'  O{i}', fontsize=8)
        ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)', title='q = 0' if panel == 1 else 'Đầu đường hàn A')
        ax.set_box_aspect([1.3, 1., 1.3]); ax.view_init(22, -65)
    fig.suptitle('Hệ D-H: z(i-1) là trục dương khớp i; O6 cần bộ đổi hệ tới flange')
    fig.tight_layout(); fig.savefig(OUT/'dh_frames.png', dpi=160); plt.close(fig)


if __name__ == '__main__':
    main()
