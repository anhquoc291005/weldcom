#!/usr/bin/env python3
"""Check trajectory rates and cross-check all six joint names and limits."""
from pathlib import Path
import json
import xml.etree.ElementTree as E
import numpy as np

ROOT=Path(__file__).resolve().parent


def main():
    source=E.parse(ROOT/'generated/abb_torch.urdf').getroot()
    joints=source.findall("joint[@type='revolute']")
    trajectory=np.loadtxt(ROOT/'results/trajectory.csv',delimiter=',',skiprows=1)
    t,q=trajectory[:,0],trajectory[:,1:]
    if len(t)<2 or not np.isfinite(trajectory).all() or np.any(np.diff(t)<=0):
        raise ValueError('Invalid trajectory samples')
    with (ROOT/'results/trajectory.csv').open() as f: header=f.readline().strip().split(',')
    assert header==['time_s',*[j.get('name')+'_rad' for j in joints]]
    limits=np.array([[float(j.find('limit').get(k)) for k in ('lower','upper','velocity')] for j in joints])
    velocity=np.diff(q,axis=0)/np.diff(t)[:,None]
    mid=(t[:-1]+t[1:])/2
    acceleration=np.diff(velocity,axis=0)/np.diff(mid)[:,None]
    max_velocity=np.max(np.abs(velocity),axis=0)
    passed=bool(np.all(q>=limits[:,0]) and np.all(q<=limits[:,1]) and np.all(max_velocity<=limits[:,2]))
    report={'passed':passed,'joint_names':[j.get('name') for j in joints],
            'duration_s':float(t[-1]),'max_segment_joint_velocity_rad_s':max_velocity.tolist(),
            'joint_velocity_limits_rad_s':limits[:,2].tolist(),
            'max_discrete_joint_acceleration_rad_s2':np.max(np.abs(acceleration),axis=0).tolist(),
            'acceleration_status':'reported only; ABB acceleration limits not available',
            'interpolation':'piecewise linear joint positions, segment velocity bounded; acceleration at knots is not guaranteed continuous',
            'scope':'simulation trajectory; not a production ABB servo program'}
    (ROOT/'results/trajectory_checks.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))
    if not passed: raise SystemExit(1)


if __name__=='__main__': main()
