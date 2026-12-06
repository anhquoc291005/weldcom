#!/usr/bin/env python3
"""Snapshot existing SR5 parameters; remove graphics only for portable checks."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def numbers(value):
    return [float(x) for x in value.split()]


def prepare(workspace):
    out = ROOT / 'inputs'
    out.mkdir(exist_ok=True)
    repo_layout = (workspace / 'trajectory/v_path').exists()
    torch_dir = workspace / ('trajectory/v_path' if repo_layout else 'trajectory/v_path')
    sim_dir = workspace / ('simulation/mujoco' if repo_layout else 'simulation/mujoco')
    cam_dir = workspace / ('simulation/camera' if repo_layout else 'simulation/camera')
    urdf_path = torch_dir / 'generated/sr5_torch.urdf'
    urdf = ET.parse(urdf_path).getroot()
    joints, links = [], []
    for i in range(1, 7):
        joint = urdf.find(f"joint[@name='joint{i}']")
        origin = joint.find('origin')
        joints.append(dict(name=f'joint{i}',
            xyz=numbers(origin.get('xyz', '0 0 0')),
            rpy=numbers(origin.get('rpy', '0 0 0')),
            axis=numbers(joint.find('axis').get('xyz'))))
        name = joint.find('child').get('link')
        inertial = urdf.find(f"link[@name='{name}']/inertial")
        inertia = inertial.find('inertia')
        links.append(dict(name=name, parent=i-1,
            mass=float(inertial.find('mass').get('value')),
            com=numbers(inertial.find('origin').get('xyz')),
            inertial_rpy=numbers(inertial.find('origin').get('rpy', '0 0 0')),
            inertia=[float(inertia.get(k)) for k in ['ixx','iyy','izz','ixy','ixz','iyz']]))
    paths = dict(bare=sim_dir/'generated/sr5_robot_only.xml',
                 torch=sim_dir/'generated/sr5_scene.xml',
                 camera=cam_dir/'generated/tee_scene.xml')
    metadata = dict(joints=joints, links=links, models={}, sources=[])
    for name, path in paths.items():
        original = ET.parse(path).getroot()
        minimal = ET.Element('mujoco', model=f'SR5_{name}_dynamics_check')
        ET.SubElement(minimal, 'compiler', angle='radian', inertiafromgeom='false', autolimits='true')
        minimal.append(copy.deepcopy(original.find('option')))
        default = ET.SubElement(minimal, 'default')
        default.append(copy.deepcopy(original.find('default/joint')))
        world = ET.SubElement(minimal, 'worldbody')
        base = copy.deepcopy(original.find("worldbody/body[@name='xMateSR5_base']"))
        # Retain every body, joint and explicit inertial in the robot subtree.
        for body in base.iter('body'):
            for item in list(body):
                if item.tag not in ['body', 'joint', 'inertial']:
                    body.remove(item)
        world.append(base)
        minimal.append(copy.deepcopy(original.find('actuator')))
        payloads = []
        flange = base.find(".//body[@name='xMateSR5_link6']")
        for body in flange.findall('body'):
            inertial = body.find('inertial')
            assert body.find('joint') is None and not body.findall('body')
            assert body.get('quat') is None and inertial.get('quat') is None
            assert body.get('euler', '0 0 0') == '0 0 0'
            payloads.append(dict(name=body.get('name'), parent=5,
                mass=float(inertial.get('mass')),
                com=[a+b for a,b in zip(numbers(body.get('pos','0 0 0')),
                                        numbers(inertial.get('pos','0 0 0')))],
                inertial_rpy=[0,0,0],
                inertia=numbers(inertial.get('diaginertia'))+[0,0,0]))
        metadata['models'][name] = dict(payloads=payloads,
            gravity=numbers(original.find('option').get('gravity')),
            damping=float(default.find('joint').get('damping')),
            armature=float(default.find('joint').get('armature')))
        ET.indent(minimal)
        ET.ElementTree(minimal).write(out/f'{name}.xml', encoding='unicode')
    all_sources = [urdf_path, *paths.values()]
    for kind, folder in [('tee','tee'), ('v_path','v_path')]:
        src = workspace / ('trajectory/'+folder if repo_layout else
                           ('trajectory/tee' if kind=='tee' else 'trajectory/v_path'))
        source = src/'results/trajectory.csv'
        shutil.copyfile(source, out/f'{kind}_trajectory.csv')
        all_sources.append(source)
    for path in all_sources:
        metadata['sources'].append(dict(path=str(path.relative_to(workspace)),
            sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    metadata['scope'] = ('Six robot joints; no contacts, joint-limit constraints, or external forces. '
        'Fixed workpieces and independent free probe removed. Explicit robot and payload inertias retained. '
        'Analytical parameters read from URDF; MuJoCo parameters copied independently from existing MJCF.')
    (out/'parameters.json').write_text(json.dumps(metadata, indent=2)+'\n')
    print(f'Prepared portable inputs: {out}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', type=Path, default=ROOT.parent)
    prepare(parser.parse_args().workspace.resolve())
