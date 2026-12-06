#!/usr/bin/env python3
"""Independent Lagrange dynamics from link COM Jacobians, with exact derivatives.

No MuJoCo calls in this module. All derivatives below use the chain/product
rules; finite differences are used only by the separate validation script.
Units: kg, m, rad, s, N.m; joint signs follow the source URDF.
"""
import json
from pathlib import Path
import numpy as np


def skew(a):
    x, y, z = a
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def rotation(axis, angle):
    k = skew(axis)
    return np.eye(3) + np.sin(angle)*k + (1-np.cos(angle))*(k@k)


def rpy_rotation(rpy):
    r, p, y = rpy
    return rotation([0,0,1], y) @ rotation([0,1,0], p) @ rotation([1,0,0], r)


def inertia_matrix(values):
    xx, yy, zz, xy, xz, yz = values
    return np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]])


class LagrangeModel:
    def __init__(self, name='torch', path=None):
        path = path or Path(__file__).parent/'inputs/parameters.json'
        self.parameters = json.loads(Path(path).read_text())
        self.name = name
        spec = self.parameters['models'][name]
        self.joints = self.parameters['joints']
        self.bodies = self.parameters['links'] + spec['payloads']
        self.gravity = np.array(spec['gravity'])
        self.armature = np.eye(6)*spec['armature']
        self.damping = np.eye(6)*spec['damping']

    def kinematics(self, q):
        """Frames and their partial derivatives wrt each of the six angles."""
        R, p = np.eye(3), np.zeros(3)
        dR, dp = np.zeros((6,3,3)), np.zeros((6,3))
        frames, origins, axes, dorigins, daxes = [], [], [], [], []
        for i, joint in enumerate(self.joints):
            offset, axis = np.array(joint['xyz']), np.array(joint['axis'])
            fixed = rpy_rotation(joint['rpy'])
            origin = p + R@offset
            dorigin = dp + np.einsum('kab,b->ka', dR, offset)
            pre = R@fixed
            dpre = dR@fixed
            a = pre@axis
            da = np.einsum('kab,b->ka', dpre, axis)
            turn = rotation(axis, q[i])
            R, dR = pre@turn, dpre@turn
            dR[i] += pre@skew(axis)@turn
            p, dp = origin, dorigin
            frames.append((R.copy(),p.copy(),dR.copy(),dp.copy()))
            origins.append(origin); axes.append(a)
            dorigins.append(dorigin); daxes.append(da)
        return frames, origins, axes, dorigins, daxes

    def mass_gravity(self, q, derivatives=True, details=False):
        frames, origins, axes, dorigins, daxes = self.kinematics(q)
        M, g, U = np.zeros((6,6)), np.zeros(6), 0.
        dM = np.zeros((6,6,6))  # dM[k,i,j] = partial M[i,j] / partial q[k]
        records = []
        for body in self.bodies:
            end = body['parent']
            R, p, dR, dp = frames[end]
            com = np.array(body['com'])
            pc = p + R@com
            dpc = dp + np.einsum('kab,b->ka', dR, com)
            Ri = rpy_rotation(body['inertial_rpy'])
            Ilocal = Ri@inertia_matrix(body['inertia'])@Ri.T
            Iworld = R@Ilocal@R.T
            Jv, Jw = np.zeros((3,6)), np.zeros((3,6))
            dJv, dJw = np.zeros((6,3,6)), np.zeros((6,3,6))
            for j in range(end+1):
                delta = pc-origins[j]
                Jv[:,j] = np.cross(axes[j], delta)
                Jw[:,j] = axes[j]
                if derivatives:
                    dJv[:,:,j] = (np.cross(daxes[j], delta) +
                                         np.cross(axes[j], dpc-dorigins[j]))
                    dJw[:,:,j] = daxes[j]
            mass = body['mass']
            Mi = mass*(Jv.T@Jv) + Jw.T@Iworld@Jw
            gi = -mass*Jv.T@self.gravity
            M += Mi; g += gi
            U -= mass*self.gravity@pc
            if derivatives:
                for k in range(6):
                    dI = dR[k]@Ilocal@R.T + R@Ilocal@dR[k].T
                    dM[k] += (mass*(dJv[k].T@Jv+Jv.T@dJv[k]) +
                        dJw[k].T@Iworld@Jw + Jw.T@dI@Jw + Jw.T@Iworld@dJw[k])
            if details:
                records.append(dict(name=body['name'], mass_kg=mass,
                    com_world_m=pc.tolist(), Jv=Jv.tolist(), Jw=Jw.tolist(),
                    I_world_kg_m2=Iworld.tolist(), M_kg_m2=Mi.tolist(), g_Nm=gi.tolist()))
        return M, g, dM, U, records

    def evaluate(self, q, velocity, acceleration):
        q, v, a = map(np.asarray, (q,velocity,acceleration))
        M, g, dM, U, _ = self.mass_gravity(q)
        Gamma = np.empty((6,6,6))
        for i in range(6):
            for j in range(6):
                for k in range(6):
                    Gamma[i,j,k] = .5*(dM[k,i,j]+dM[j,i,k]-dM[i,j,k])
        C = np.einsum('ijk,k->ij', Gamma, v)
        c = C@v
        inertia = M@a
        rotor = self.armature@a
        damping = self.damping@v
        tau_rigid = inertia+c+g
        return dict(M=M, M_effective=M+self.armature, dM=dM, C=C, c=c, g=g,
            inertial=inertia, rotor=rotor, damping=damping,
            tau_rigid=tau_rigid, tau=tau_rigid+rotor+damping,
            kinetic=.5*v@(M+self.armature)@v, potential=U)

    def point_jacobian(self, q, local_point):
        frames, origins, axes, _, _ = self.kinematics(q)
        R,p,_,_ = frames[-1]
        point = p+R@np.asarray(local_point)
        return np.vstack((np.column_stack([np.cross(axes[j], point-origins[j])
                                          for j in range(6)]), np.column_stack(axes)))
