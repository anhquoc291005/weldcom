#!/usr/bin/env python3
"""Fetch pinned community geometry; build an explicitly estimated dynamics model."""
from pathlib import Path
import hashlib
import json
import struct
import urllib.request
import xml.etree.ElementTree as E
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'generated'
ASSETS = ROOT / 'assets'
REV = 'ab6aa489855256de07ba46c7b45887fdbc42b607'
PREFIX = 'library/ABB/IRB1520ID_4_150_v1/'
BASE = f'https://raw.githubusercontent.com/work-r-labs/robots/{REV}/'


def box_stl(path, size):
    vertices = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * np.array(size)/2
    faces = [(0,1,3),(0,3,2),(4,6,7),(4,7,5),(0,4,5),(0,5,1),
             (2,3,7),(2,7,6),(0,2,6),(0,6,4),(1,5,7),(1,7,3)]
    with path.open('wb') as f:
        f.write(b'ABB demo plate'.ljust(80,b'\0') + struct.pack('<I',len(faces)))
        for face in faces:
            points=vertices[list(face)]
            normal=np.cross(points[1]-points[0],points[2]-points[0])
            normal/=np.linalg.norm(normal)
            f.write(struct.pack('<12fH',*normal,*points.flatten(),0))


# Upstream (work-r-labs) uses -Y/-X for joints 2-5, the opposite of the ABB
# controller (J2+ forward, J3+ down, J4+ about +X, J5+ down). Rewrite to ABB
# signs so joint angles can go to the robot unchanged. J5 bound per ABB product
# spec 3HAC090443 Rev. E and datasheet 2024: +-135 deg. Idempotent; applied after every download.
ABB_AXES={'joint_2':'0.0 1.0 0.0','joint_3':'0.0 1.0 0.0','joint_4':'1.0 0.0 0.0','joint_5':'0.0 1.0 0.0'}
ABB_J5_LIMIT=('-2.356','2.356')


def to_abb_convention(urdf_path, limits_path):
    import re
    text=urdf_path.read_text()
    for name,axis in ABB_AXES.items():
        start=text.index(f'<joint name="{name}"'); end=text.index('</joint>',start)
        block=re.sub(r'<axis xyz="[^"]*"/>',f'<axis xyz="{axis}"/>',text[start:end])
        if name=='joint_5':
            block=re.sub(r'lower="[^"]*" upper="[^"]*"','lower="%s" upper="%s"'%ABB_J5_LIMIT,block)
        text=text[:start]+block+text[end:]
    urdf_path.write_text(text)
    lines=limits_path.read_text().splitlines(keepends=True)
    lines[4]=re.sub(r'lower="[^"]*" upper="[^"]*"','lower="%s" upper="%s"'%ABB_J5_LIMIT,lines[4])
    limits_path.write_text(''.join(lines))


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    ASSETS.mkdir(exist_ok=True)
    files=['IRB1520ID_4_150.urdf','limits.xml',*[f'meshes/{name}.stl' for name in ['base_link',*[f'link_{i}' for i in range(1,7)]]]]
    manifest={}
    for name in files+['LICENSE']:
        dest=ASSETS/name
        dest.parent.mkdir(exist_ok=True,parents=True)
        url=BASE+('LICENSE' if name=='LICENSE' else PREFIX+name)
        if not dest.exists():
            print('Downloading',name,flush=True)
            with urllib.request.urlopen(url,timeout=60) as response:
                content=response.read()
            if content.startswith(b'version https://git-lfs'):
                raise RuntimeError(f'{name} is a Git LFS pointer, not a mesh')
            dest.write_bytes(content)
        manifest[name]={'url':url,'sha256':hashlib.sha256(dest.read_bytes()).hexdigest()}
    to_abb_convention(ASSETS/files[0],ASSETS/files[1])
    for name in files[:2]:
        manifest[name]['sha256_after_abb_convention']=hashlib.sha256((ASSETS/name).read_bytes()).hexdigest()
    robot=E.parse(ASSETS/files[0]).getroot()
    robot.set('name','abb_irb1520id_demo')
    for mesh in robot.findall('.//mesh'):
        filename=mesh.get('filename')
        mesh.set('filename',(ASSETS/'meshes'/Path(filename).name).as_uri())
    inertials=robot.findall('link/inertial')
    original_mass=sum(float(i.find('mass').get('value')) for i in inertials)
    scale=170/original_mass
    # A transparent numerical approximation, NOT recovered ABB mass properties.
    for inertia in inertials:
        mass=inertia.find('mass')
        mass.set('value',str(float(mass.get('value'))*scale))
        tensor=inertia.find('inertia')
        for k,v in tensor.attrib.items(): tensor.set(k,str(float(v)*scale))
    assumed_effort=[1000,1000,600,200,150,100]
    for i,j in enumerate(robot.findall("joint[@type='revolute']")):
        j.find('limit').set('effort',str(assumed_effort[i]))
    E.SubElement(robot,'link',name='world')
    j=E.SubElement(robot,'joint',name='world_to_base',type='fixed')
    E.SubElement(j,'parent',link='world'); E.SubElement(j,'child',link='base_link')
    E.SubElement(j,'origin',xyz='0 0 0',rpy='0 0 0')
    tcp=E.SubElement(robot,'link',name='welding_tcp')
    for kind in ('visual','collision'):
        item=E.SubElement(tcp,kind)
        E.SubElement(item,'origin',xyz='0 0 -0.095',rpy='0 0 0')
        E.SubElement(E.SubElement(item,'geometry'),'cylinder',radius='0.006',length='0.15')
        if kind=='visual': E.SubElement(E.SubElement(item,'material',name='copper'),'color',rgba='.95 .42 .1 1')
    j=E.SubElement(robot,'joint',name='flange_to_tcp',type='fixed')
    E.SubElement(j,'parent',link='flange'); E.SubElement(j,'child',link='welding_tcp')
    E.SubElement(j,'origin',xyz='0 0 .18',rpy='0 0 0')
    semantic=E.Element('robot',name=robot.get('name'))
    group=E.SubElement(semantic,'group',name='abb_arm')
    E.SubElement(group,'chain',base_link='base_link',tip_link='welding_tcp')
    for joint in robot.findall('joint'):
        a,b=joint.find('parent').get('link'),joint.find('child').get('link')
        if a!='world': E.SubElement(semantic,'disable_collisions',link1=a,link2=b,reason='Adjacent')
    # Fixed flange/tool frames have no geometry; the tool is physically adjacent to link_6.
    E.SubElement(semantic,'disable_collisions',link1='link_6',link2='welding_tcp',reason='Adjacent')
    urdf=E.tostring(robot,encoding='unicode'); srdf=E.tostring(semantic,encoding='unicode')
    (OUT/'abb_torch.urdf').write_text(urdf)
    (OUT/'abb_torch.srdf').write_text(srdf)
    params={'robot_description':urdf,'robot_description_semantic':srdf,
            'robot_description_kinematics':{'abb_arm':{'kinematics_solver':'kdl_kinematics_plugin/KDLKinematicsPlugin',
            'kinematics_solver_timeout':.05,'kinematics_solver_search_resolution':.005}}}
    (OUT/'params.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
    seam=np.array([[.78,-.13,.65],[.95,0,.65],[.78,.13,.65]])
    fixture={'table':{'center':[.88,0,.555],'size':[.65,.55,.15]},
             'work_origin_m':[.88,0,.64],'seam_endpoints_world_m':seam.tolist(),
             'plate_size_m':[.45,.40,.02],'tcp_clearance_m':0.0,
             'note':'Illustrative V path above solid plate; no arc or material process.'}
    (OUT/'scene.json').write_text(json.dumps(fixture,indent=2))
    box_stl(OUT/'workpiece_mm.stl',np.array(fixture['plate_size_m'])*1000)
    scene_params={'table_center':fixture['table']['center'],'table_size':fixture['table']['size'],
                  'workpiece_origin':fixture['work_origin_m']}
    scene_params={key:[float(x) for x in value] for key,value in scene_params.items()}
    (OUT/'scene_params.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':scene_params}}))
    # 5 mm/s with smooth speed ramps at the start, corner and end of each segment.
    rows=[]; offset=0.0
    for a,b in zip(seam[:-1],seam[1:]):
        duration=float(np.linalg.norm(b-a)/.005*1.5)
        times=np.linspace(0,duration,int(np.ceil(duration/.05))+1)
        for k,t in enumerate(times):
            if rows and k==0: continue
            u=t/duration; s=3*u*u-2*u*u*u
            rows.append([offset+t,*(a+s*(b-a)),1,0,0,0])
        offset+=duration
    np.savetxt(OUT/'targets.csv',rows,delimiter=',',header='time_s,x_m,y_m,z_m,qx,qy,qz,qw',comments='')
    report={'repository':'https://github.com/work-r-labs/robots','revision':REV,'files':manifest,
            'upstream_mass_sum_kg':original_mass,'estimated_mass_scale':scale,'estimated_robot_mass_kg':170,
            'joint_convention':'ABB controller signs: axes J2,J3,J5=+Y, J4=+X (upstream -Y/-X); J5 limit +-135 deg',
            'dynamics_status':'ESTIMATED: uniform scaling of upstream masses and inertias; COMs unverified; not ABB dynamics',
            'assumed_motor_limits_Nm':assumed_effort,'geometry_status':'community model; validate against ABB CAD before hardware use',
            'ABB_CAD_STEP':'https://search.abb.com/library/Download.aspx?Action=Launch&DocumentID=9AKK106930A6517&DocumentPartId=&LanguageCode=en'}
    (OUT/'sources.json').write_text(json.dumps(report,indent=2))
    print(f'Prepared ABB model; estimated mass scaling {original_mass:.3f} -> 170 kg; {len(rows)} Cartesian targets')


if __name__=='__main__': main()
