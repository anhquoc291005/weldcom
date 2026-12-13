"""Build the camera-scan robot/scene models without touching the welding demo files.

Outputs (camera_scan/generated/):
  abb_camera.urdf       robot + camera proxy (camera REPLACES the welding torch) + ros2_control tag
  abb_camera.srdf       group abb_camera: base_link -> camera_optical
  abb_camera_scene.xml  MuJoCo scene (robot, camera, table, plate, obstacles) for mj_step physics
  moveit_params.yaml    parameters for the in-process MoveIt tool and move_group
  ros2_controllers.yaml controller_manager + joint_trajectory_controller
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as E
from pathlib import Path

import numpy as np
import yaml

from .config import ABB_ROOT, SCAN_ROOT, T_flange_camera, boxes, rpy_matrix

JOINTS = [f'joint_{i}' for i in range(1, 7)]
# Same feedback gains as simulate.py (2 ms step, estimated dynamics).
KP = [10000., 10000., 7000., 120., 100., 70.]
KD = [120., 220., 90., 3., 2., 1.]


class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def dump(data):
    return yaml.dump(data, Dumper=_NoAlias, width=10**9, sort_keys=False)


def fmt(v):
    return ' '.join(f'{float(x):.12g}' for x in v)


def _rpy_from_matrix(R):
    pitch = np.arcsin(-np.clip(R[2, 0], -1, 1))
    if abs(np.cos(pitch)) < 1e-9:
        return [np.arctan2(-R[1, 2], R[1, 1]), pitch, 0.0]
    return [np.arctan2(R[2, 1], R[2, 2]), pitch, np.arctan2(R[1, 0], R[0, 0])]


def _box_inertia(m, s):
    x, y, z = s
    return {'ixx': m*(y*y+z*z)/12, 'iyy': m*(x*x+z*z)/12, 'izz': m*(x*x+y*y)/12, 'ixy': 0, 'ixz': 0, 'iyz': 0}


def _link(robot, name, geom=None, origin_xyz=(0, 0, 0), mass=None, inertia=None, rgba='.15 .2 .25 1'):
    link = E.SubElement(robot, 'link', name=name)
    if mass is not None:
        i = E.SubElement(link, 'inertial')
        E.SubElement(i, 'origin', xyz=fmt(origin_xyz), rpy='0 0 0')
        E.SubElement(i, 'mass', value=str(mass))
        E.SubElement(i, 'inertia', **{k: f'{v:.9g}' for k, v in inertia.items()})
    if geom is not None:
        for kind in ('visual', 'collision'):
            item = E.SubElement(link, kind)
            E.SubElement(item, 'origin', xyz=fmt(origin_xyz), rpy='0 0 0')
            g = E.SubElement(item, 'geometry')
            E.SubElement(g, geom[0], **geom[1])
            if kind == 'visual':
                E.SubElement(E.SubElement(item, 'material', name=f'{name}_mat'), 'color', rgba=rgba)
    return link


def _fixed(robot, name, parent, child, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    j = E.SubElement(robot, 'joint', name=name, type='fixed')
    E.SubElement(j, 'parent', link=parent)
    E.SubElement(j, 'child', link=child)
    E.SubElement(j, 'origin', xyz=fmt(xyz), rpy=fmt(rpy))


def build_urdf(cfg, out_dir: Path, hardware='mujoco'):
    src = ABB_ROOT / cfg['robot']['source_urdf']
    if not src.exists():
        raise FileNotFoundError(f'{src} missing: run python3 abb_irb1520id/prepare.py first')
    robot = E.parse(src).getroot()
    robot.set('name', 'abb_irb1520id_camera_scan')
    # Camera replaces the welding torch (separate scan setup, reference demo convention).
    for link in robot.findall("link[@name='welding_tcp']"):
        robot.remove(link)
    for joint in robot.findall("joint[@name='flange_to_tcp']"):
        robot.remove(joint)
    cam = cfg['camera']
    mount = cam['mount']
    L, r = float(mount['length_m']), float(mount['radius_m'])
    _link(robot, 'camera_mount', ('cylinder', {'radius': str(r), 'length': str(L)}), (0, 0, L/2),
          float(mount['mass_kg']), _box_inertia(float(mount['mass_kg']), [2*r, 2*r, L]), '.3 .3 .33 1')
    _fixed(robot, 'flange_to_camera_mount', 'flange', 'camera_mount')
    T = T_flange_camera(cfg)
    _link(robot, 'camera_optical')
    _fixed(robot, 'flange_to_camera_optical', 'flange', 'camera_optical', T[:3, 3], _rpy_from_matrix(T[:3, :3]))
    hs = cam['housing_size_m']
    hc = cam['housing_center_in_optical_m']
    _link(robot, 'camera_body', ('box', {'size': fmt(hs)}), hc, float(cam['mass_kg']),
          _box_inertia(float(cam['mass_kg']), hs), '.12 .22 .31 1')
    _fixed(robot, 'camera_optical_to_body', 'camera_optical', 'camera_body')
    rc = E.SubElement(robot, 'ros2_control', name='abb_irb1520id_sim', type='system')
    hw = E.SubElement(rc, 'hardware')
    home = cfg['robot']['home_q_rad']
    if hardware == 'mujoco':
        E.SubElement(hw, 'plugin').text = 'abb_mujoco_hardware/MujocoSystem'
        E.SubElement(hw, 'param', name='mjcf_path').text = str((out_dir / 'abb_camera_scene.xml').resolve())
        E.SubElement(hw, 'param', name='kp').text = fmt(KP)
        E.SubElement(hw, 'param', name='kd').text = fmt(KD)
        E.SubElement(hw, 'param', name='report_path').text = str((out_dir / 'hardware_report.json').resolve())
    elif hardware == 'mock':
        E.SubElement(hw, 'plugin').text = 'mock_components/GenericSystem'
    else:
        raise ValueError('hardware must be mujoco or mock (real ABB: swap to abb_hardware_interface, see README_VI.md)')
    for name, q0 in zip(JOINTS, home):
        j = E.SubElement(rc, 'joint', name=name)
        E.SubElement(j, 'command_interface', name='position')
        E.SubElement(j, 'command_interface', name='velocity')
        s = E.SubElement(j, 'state_interface', name='position')
        E.SubElement(s, 'param', name='initial_value').text = f'{q0:.9g}'
        E.SubElement(j, 'state_interface', name='velocity')
    E.indent(robot)
    return E.tostring(robot, encoding='unicode')


def build_srdf(cfg, urdf_text):
    robot = E.fromstring(urdf_text)
    s = E.Element('robot', name=robot.get('name'))
    g = E.SubElement(s, 'group', name=cfg['robot']['group'])
    E.SubElement(g, 'chain', base_link='base_link', tip_link=cfg['robot']['camera_link'])
    gs = E.SubElement(s, 'group_state', name='home', group=cfg['robot']['group'])
    for name, q in zip(JOINTS, cfg['robot']['home_q_rad']):
        E.SubElement(gs, 'joint', name=name, value=f'{q:.9g}')
    pairs = []
    for joint in robot.findall('joint'):
        a, b = joint.find('parent').get('link'), joint.find('child').get('link')
        if a != 'world':
            pairs.append((a, b))
    # flange/tool0/camera_optical carry no geometry; the camera hardware is rigidly fixed to link_6.
    pairs += [('link_6', 'camera_mount'), ('link_6', 'camera_body'), ('camera_mount', 'camera_body')]
    for a, b in pairs:
        E.SubElement(s, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
    E.indent(s)
    return E.tostring(s, encoding='unicode')


def moveit_params(cfg, urdf_text, srdf_text):
    jl = yaml.safe_load((ABB_ROOT / cfg['robot']['joint_limits_file']).read_text())
    group = cfg['robot']['group']
    req = ['default_planning_request_adapters/ResolveConstraintFrames',
           'default_planning_request_adapters/ValidateWorkspaceBounds',
           'default_planning_request_adapters/CheckStartStateBounds',
           'default_planning_request_adapters/CheckStartStateCollision']
    p = {
        'robot_description': urdf_text,
        'robot_description_semantic': srdf_text,
        'robot_description_kinematics': {group: {
            'kinematics_solver': 'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_timeout': float(cfg['feasibility']['kdl_timeout_s']),
            'kinematics_solver_search_resolution': 0.005}},
        'robot_description_planning': {
            'default_velocity_scaling_factor': jl.get('default_velocity_scaling_factor', 0.5),
            'default_acceleration_scaling_factor': jl.get('default_acceleration_scaling_factor', 0.5),
            'joint_limits': jl['joint_limits'],
            # Pilz requires Cartesian limits even for PTP; values are simulation assumptions.
            'cartesian_limits': {'max_trans_vel': 0.5, 'max_trans_acc': 1.0, 'max_trans_dec': -1.0, 'max_rot_vel': 1.57}},
        'planning_pipelines': {'pipeline_names': ['ompl', 'pilz']},
        'default_planning_pipeline': 'ompl',
        'ompl': {
            'planning_plugins': ['ompl_interface/OMPLPlanner'],
            'request_adapters': req,
            'response_adapters': ['default_planning_response_adapters/AddTimeOptimalParameterization',
                                  'default_planning_response_adapters/ValidateSolution'],
            'planner_configs': {'RRTConnectkConfigDefault': {'type': 'geometric::RRTConnect', 'range': 0.0}},
            group: {'planner_configs': ['RRTConnectkConfigDefault'], 'default_planner_config': 'RRTConnectkConfigDefault',
                    'longest_valid_segment_fraction': 0.002, 'projection_evaluator': 'joints(joint_1,joint_2)',
                    'enforce_joint_model_state_space': False}},
        'pilz': {
            'planning_plugins': ['pilz_industrial_motion_planner/CommandPlanner'],
            'request_adapters': req,
            'response_adapters': ['default_planning_response_adapters/ValidateSolution'],
            'default_planner_config': 'PTP',
            'capabilities': 'pilz_industrial_motion_planner/MoveGroupSequenceAction pilz_industrial_motion_planner/MoveGroupSequenceService'},
        # move_group execution through ros2_control (simulation now, ABB driver later).
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['joint_trajectory_controller'],
            'joint_trajectory_controller': {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                                            'default': True, 'joints': JOINTS}},
        'trajectory_execution': {'allowed_execution_duration_scaling': 1.5, 'allowed_goal_duration_margin': 1.0,
                                 'allowed_start_tolerance': 0.01, 'execution_duration_monitoring': True},
        'publish_robot_description_semantic': True,
    }
    return p


def controllers_yaml():
    return {
        'controller_manager': {'ros__parameters': {
            'update_rate': 500,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            'joint_trajectory_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
        'joint_trajectory_controller': {'ros__parameters': {
            'joints': JOINTS,
            'command_interfaces': ['position', 'velocity'],
            'state_interfaces': ['position', 'velocity'],
            'interpolation_method': 'splines',
            'allow_partial_joints_goal': False,
            'open_loop_control': False,
            'set_last_command_interface_value_as_state_on_activation': True,
            # PD is closed inside the hardware (MuJoCo motor torques); JTC sends q and dq references,
            # exactly the position+velocity interfaces an ABB EGM driver exposes.
            'constraints': {'stopped_velocity_tolerance': 0.01, 'goal_time': 1.0,
                            **{j: {'trajectory': 0.05, 'goal': 0.005} for j in JOINTS}}}},
    }


def build_mjcf(cfg, urdf_text, out_path: Path):
    """URDF -> MJCF with the same conventions as build_model.py (estimated dynamics, mesh hulls)."""
    urdf = E.fromstring(urdf_text)
    xml = E.Element('mujoco', model='ABB_IRB1520ID_camera_scan')
    E.SubElement(xml, 'compiler', angle='radian', inertiafromgeom='false', autolimits='true')
    E.SubElement(xml, 'option', timestep='0.002', gravity='0 0 -9.81', integrator='implicitfast', solver='Newton')
    d = E.SubElement(xml, 'default')
    E.SubElement(d, 'joint', damping='0.2', armature='0.01')
    E.SubElement(d, 'geom', friction='0.6 0.005 0.0001', solref='0.01 1', solimp='0.9 0.95 0.001')
    vis = E.SubElement(xml, 'visual')
    E.SubElement(vis, 'global', offwidth='1280', offheight='800')
    E.SubElement(vis, 'headlight', ambient='0.35 0.35 0.35', diffuse='0.7 0.7 0.7')
    E.SubElement(xml, 'statistic', center='0.7 0 0.7', extent='2.0')
    asset = E.SubElement(xml, 'asset')
    E.SubElement(asset, 'texture', name='checker', type='2d', builtin='checker', rgb1='.16 .19 .23', rgb2='.23 .27 .31', width='256', height='256')
    E.SubElement(asset, 'material', name='floor_mat', texture='checker', texrepeat='8 8', reflectance='.1')
    world = E.SubElement(xml, 'worldbody')
    E.SubElement(world, 'light', pos='0 -1 2.5', dir='0 0.3 -1', diffuse='.8 .8 .8')
    E.SubElement(world, 'geom', name='floor', type='plane', size='3 3 .1', material='floor_mat')
    colors = {'table': '.24 .28 .33 1', 'workpiece': '.38 .52 .63 1'}
    for name, T, size in boxes(cfg):
        q = _quat_wxyz(T[:3, :3])
        E.SubElement(world, 'geom', name=name, type='box', pos=fmt(T[:3, 3]), quat=fmt(q), size=fmt(size/2),
                     rgba=colors.get(name, '.7 .45 .2 1'))
    links = {l.get('name'): l for l in urdf.findall('link')}
    children = {}
    for j in urdf.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)
    joints = []

    def add(parent, name, joint=None):
        link = links[name]
        attrs = {'name': name}
        if joint is not None and joint.find('origin') is not None:
            o = joint.find('origin')
            attrs.update(pos=o.get('xyz', '0 0 0'), euler=o.get('rpy', '0 0 0'))
        body = E.SubElement(parent, 'body', **attrs)
        if joint is not None and joint.get('type') == 'revolute':
            lim = joint.find('limit')
            E.SubElement(body, 'joint', name=joint.get('name'), type='hinge', axis=joint.find('axis').get('xyz'),
                         range=f'{lim.get("lower")} {lim.get("upper")}')
            joints.append((joint.get('name'), float(lim.get('effort'))))
        inertial = link.find('inertial')
        if inertial is not None:
            i = {k: float(v) for k, v in inertial.find('inertia').attrib.items()}
            E.SubElement(body, 'inertial', pos=inertial.find('origin').get('xyz'), mass=inertial.find('mass').get('value'),
                         fullinertia=fmt([i[k] for k in ['ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz']]))
        for kind in ('visual', 'collision'):
            for k, item in enumerate(link.findall(kind)):
                g = item.find('geometry')
                a = {'name': f'{name}_{kind}_{k}', 'group': '1' if kind == 'visual' else '3',
                     'contype': '0' if kind == 'visual' else '1', 'conaffinity': '0' if kind == 'visual' else '1',
                     'rgba': '.8 .84 .88 1' if kind == 'visual' else '.7 .2 .2 0'}
                o = item.find('origin')
                if o is not None:
                    a.update(pos=o.get('xyz', '0 0 0'), euler=o.get('rpy', '0 0 0'))
                if g.find('mesh') is not None:
                    mn = f'{name}_{kind}_mesh_{k}'
                    E.SubElement(asset, 'mesh', name=mn, file=g.find('mesh').get('filename').removeprefix('file://'),
                                 scale=g.find('mesh').get('scale', '1 1 1'))
                    a.update(type='mesh', mesh=mn)
                elif g.find('cylinder') is not None:
                    c = g.find('cylinder')
                    a.update(type='cylinder', size=f'{c.get("radius")} {float(c.get("length"))/2}')
                elif g.find('box') is not None:
                    a.update(type='box', size=fmt(np.fromstring(g.find('box').get('size'), sep=' ')/2))
                else:
                    raise ValueError(f'unsupported geometry in {name}')
                if kind == 'visual' and name.startswith('camera'):
                    a['rgba'] = '.12 .22 .31 1' if name == 'camera_body' else '.3 .3 .33 1'
                E.SubElement(body, 'geom', **a)
        if name == 'camera_optical':
            E.SubElement(body, 'site', name='camera_optical', size='.004', rgba='.1 .8 1 1')
            # MuJoCo cameras look along -z with +y up; optical frame looks along +z with +y down.
            E.SubElement(body, 'camera', name='scan_camera', pos='0 0 0', quat='0 1 0 0', fovy='42')
        for child in children.get(name, []):
            add(body, child.find('child').get('link'), child)

    for j in children.get('world', []):
        add(world, j.find('child').get('link'), j)
    contact = E.SubElement(xml, 'contact')
    for j in urdf.findall('joint'):
        a, b = j.find('parent').get('link'), j.find('child').get('link')
        if a != 'world':
            E.SubElement(contact, 'exclude', body1=a, body2=b)
    for a, b in [('link_6', 'camera_mount'), ('link_6', 'camera_body'), ('camera_mount', 'camera_body')]:
        E.SubElement(contact, 'exclude', body1=a, body2=b)
    act = E.SubElement(xml, 'actuator')
    for name, effort in joints:
        E.SubElement(act, 'motor', name=f'{name}_torque', joint=name, gear='1', ctrllimited='true', ctrlrange=fmt([-effort, effort]))
    E.indent(xml)
    E.ElementTree(xml).write(out_path, encoding='unicode')
    return [n for n, _ in joints]


def _quat_wxyz(R):
    from .geometry import quat_xyzw
    x, y, z, w = quat_xyzw(R)
    return [w, x, y, z]


def build_all(cfg, out_dir: Path | None = None, hardware='mujoco'):
    out_dir = Path(out_dir or SCAN_ROOT / 'generated')
    out_dir.mkdir(parents=True, exist_ok=True)
    urdf = build_urdf(cfg, out_dir, hardware)
    srdf = build_srdf(cfg, urdf)
    (out_dir / 'abb_camera.urdf').write_text(urdf)
    (out_dir / 'abb_camera.srdf').write_text(srdf)
    build_mjcf(cfg, urdf, out_dir / 'abb_camera_scene.xml')
    params = moveit_params(cfg, urdf, srdf)
    (out_dir / 'moveit_params.yaml').write_text(dump({'/**': {'ros__parameters': params}}))
    (out_dir / 'ros2_controllers.yaml').write_text(dump(controllers_yaml()))
    scene = {'boxes': [{'name': n, 'T_world_box': T.tolist(), 'size_m': s.tolist()} for n, T, s in boxes(cfg)]}
    (out_dir / 'scene_boxes.json').write_text(json.dumps(scene, indent=2))
    return out_dir
