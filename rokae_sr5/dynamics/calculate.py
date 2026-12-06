#!/usr/bin/env python3
"""Compute a user-specified SR5 state with independent Lagrange dynamics."""
import argparse
import json
import numpy as np
from dynamics import LagrangeModel


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model',choices=['bare','torch','camera'],default='torch')
    parser.add_argument('--q-deg',nargs=6,type=float,default=[0,30,-60,0,-90,0],
                        help='Six URDF angles in degrees')
    parser.add_argument('--qd',nargs=6,type=float,default=[0]*6,help='rad/s')
    parser.add_argument('--qdd',nargs=6,type=float,default=[0]*6,help='rad/s^2')
    parser.add_argument('--wrench',nargs=6,type=float,default=[0]*6,
                        help='External wrench ON robot in world coordinates: Fx Fy Fz Nx Ny Nz')
    parser.add_argument('--point-flange',nargs=3,type=float,default=[0,0,.18],
                        help='Wrench application point in flange coordinates, m; default is torch TCP')
    args=parser.parse_args()
    inputs=np.array(args.q_deg+args.qd+args.qdd+args.wrench+args.point_flange)
    if not np.all(np.isfinite(inputs)):parser.error('All inputs must be finite')
    model=LagrangeModel(args.model)
    q=np.deg2rad(args.q_deg)
    values=model.evaluate(q,args.qd,args.qdd)
    external=model.point_jacobian(q,args.point_flange).T@np.array(args.wrench)
    result=dict(model=args.model,convention='URDF; SI units',q_rad=q.tolist(),
                qdot_rad_s=args.qd,qddot_rad_s2=args.qdd)
    for key in ['M','M_effective','C','inertial','c','g','rotor','damping','tau_rigid','tau']:
        result[key]=values[key].tolist()
    result['JT_F_external_Nm']=external.tolist()
    result['required_motor_torque_Nm']=(values['tau']-external).tolist()
    print(json.dumps(result,indent=2))


if __name__=='__main__':main()
