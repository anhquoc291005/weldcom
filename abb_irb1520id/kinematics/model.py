"""Independent FK, classic DH, Jacobian and two IK methods for the pinned URDF.

SI units; q follows the URDF positive axes, which match the ABB controller
(J2+ forward, J3+ down, J4+ about +X, J5+ down). This is a community geometry model,
not an ABB calibrated controller model. No collision checking is done here.
"""
from pathlib import Path
from itertools import product
import argparse
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import brentq, minimize_scalar
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
A = np.array([.16, .59, .2, 0., 0., 0.])
D = np.array([.453, 0., -.000676, -.723, .000676, .189629])
ALPHA = np.deg2rad([90., 0., -90., 90., 90., 0.])
OFFSET = np.deg2rad([0., 90., 0., 0., 0., 0.])
# The DH table and _branch were derived for the upstream -Y/-X axes; with the
# ABB-sign URDF, theta_i = DH_SIGN_i * q_i + OFFSET_i.
DH_SIGN = np.array([1., -1., -1., -1., -1., 1.])
DH6_TO_LINK6 = np.array([[0., 0., 1., 0.], [0., -1., 0., 0.],
                        [1., 0., 0., 0.], [0., 0., 0., 1.]])


def rx(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])


def ry(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def rz(t):
    c, s = np.cos(t), np.sin(t)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def origin(element):
    T = np.eye(4)
    if element is not None:
        T[:3, 3] = np.fromstring(element.get('xyz', '0 0 0'), sep=' ')
        T[:3, :3] = Rotation.from_euler(
            'xyz', np.fromstring(element.get('rpy', '0 0 0'), sep=' ')).as_matrix()
    return T


def pose_error(target, actual):
    return np.r_[target[:3, 3] - actual[:3, 3],
                 Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()]


def check_pose(T):
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('Target must be a finite 4 x 4 homogeneous transform')
    R = T[:3, :3]
    if (not np.allclose(T[3], [0, 0, 0, 1], atol=1e-10, rtol=0)
            or not np.allclose(R.T @ R, np.eye(3), atol=1e-8, rtol=0)
            or abs(np.linalg.det(R) - 1) > 1e-8):
        raise ValueError('Invalid homogeneous transform / rotation')
    return T


class Robot:
    def __init__(self):
        self.xml = ET.parse(ROOT / 'assets/IRB1520ID_4_150.urdf').getroot()
        self.joints = [self.xml.find(f"joint[@name='joint_{i}']") for i in range(1, 7)]
        self.origins = [origin(j.find('origin')) for j in self.joints]
        self.axes = np.array([np.fromstring(j.find('axis').get('xyz'), sep=' ') for j in self.joints])
        self.limits = np.array([[float(j.find('limit').get(k)) for k in ('lower', 'upper')]
                                for j in self.joints])
        self.flange = origin(self.xml.find("joint[@name='joint_6-flange']/origin"))
        self.tool = np.eye(4)
        self.tool[2, 3] = .18  # same explicit illustrative tool as prepare.py
        self.adapter = self.flange @ self.tool

    def fk_jacobian(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('q must contain six finite joint angles in radians')
        T = np.eye(4)
        centers, axes, frames = [], [], [T.copy()]
        for o, a, angle in zip(self.origins, self.axes, q):
            T = T @ o
            centers.append(T[:3, 3].copy())
            axes.append(T[:3, :3] @ a)
            M = np.eye(4)
            M[:3, :3] = Rotation.from_rotvec(a * angle).as_matrix()
            T = T @ M
            frames.append(T.copy())
        T = T @ self.adapter
        J = np.column_stack([np.r_[np.cross(a, T[:3, 3] - p), a]
                             for a, p in zip(axes, centers)])
        return T, J, frames

    def fk(self, q):
        return self.fk_jacobian(q)[0]

    def dh_frames(self, q):
        T = np.eye(4)
        frames = [T.copy()]
        for a, d, alpha, theta in zip(A, D, ALPHA, DH_SIGN*np.asarray(q) + OFFSET):
            c, s, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
            T = T @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                              [0., sa, ca, d], [0., 0., 0., 1.]])
            frames.append(T.copy())
        return frames

    def fk_dh(self, q):
        return self.dh_frames(q)[-1] @ DH6_TO_LINK6 @ self.adapter

    def ik_numeric(self, target, seed, max_iterations=180):
        """Bounded damped SVD with line search; raises instead of returning a bad pose.

        Translation rows are scaled by a 1.5 m characteristic length. A local
        solver may fail for a reachable target; use another seed/global scan.
        """
        target = check_pose(target)
        q = np.asarray(seed, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError('seed must contain six finite angles')
        q = np.clip(q, self.limits[:, 0], self.limits[:, 1])
        weights = np.array([1/1.5]*3 + [1.]*3)
        for iteration in range(max_iterations):
            T, J, _ = self.fk_jacobian(q)
            error = pose_error(target, T)
            if np.linalg.norm(error[:3]) < 1e-10 and np.linalg.norm(error[3:]) < 1e-10:
                return q, iteration
            U, s, Vt = np.linalg.svd(weights[:, None] * J)
            damping = max(1e-7, .01 * max(0., 1 - s[-1]/.03))
            step = Vt.T @ ((s/(s*s + damping*damping)) * (U.T @ (weights*error)))
            step *= min(1., .25 / max(np.max(np.abs(step)), 1e-15))
            accepted = False
            for power in range(14):
                trial = np.clip(q + step/(2**power), self.limits[:, 0], self.limits[:, 1])
                if np.linalg.norm(weights*pose_error(target, self.fk(trial))) < np.linalg.norm(weights*error):
                    q, accepted = trial, True
                    break
            if not accepted:
                break
        raise ValueError(f'Local IK did not converge; residual={pose_error(target, self.fk(q)).tolist()}')

    def _branch(self, R, p, q6, shoulder, elbow):
        W = R @ rx(-q6)
        y5 = W[:, 1]
        P = p - .189629*R[:, 0] + .000676*y5
        rho = np.hypot(P[0], P[1])
        if rho < .000676:
            return None
        gamma = np.arcsin(np.clip(.000676/rho, -1., 1.))
        q1 = np.arctan2(P[1], P[0]) - (gamma if shoulder == 1 else np.pi-gamma)
        radial = np.cos(q1)*P[0] + np.sin(q1)*P[1] - .16
        height = P[2] - .453
        L, M = .59, np.hypot(.723, .2)
        cosine = (radial**2 + height**2 - L**2 - M**2)/(2*L*M)
        if abs(cosine) > 1 + 1e-12:
            return None
        delta = elbow*np.arccos(np.clip(cosine, -1., 1.))
        q2 = np.arctan2(height, radial) - np.arctan2(M*np.sin(delta), L+M*np.cos(delta)) - np.pi/2
        q3 = delta - np.arctan2(.2, .723) + np.pi/2
        R03 = rz(q1) @ ry(-q2-q3)
        B = R03.T @ W
        q4 = np.arctan2(-B[2, 1], B[1, 1])
        q5 = np.arctan2(-B[0, 2], B[0, 0])
        return B[0, 1], DH_SIGN*np.array([q1, q2, q3, q4, q5, q6])

    def ik_semi_analytic(self, target, samples=360):
        """Four arm branches + a scalar q6 root scan, following the SR5 approach.

        Returns verified in-limit candidates, including valid 2*pi turns.
        Finite scanning is not a proof that all roots have been found. Tangent
        roots, branch boundaries and singular families can require refinement.
        """
        target = check_pose(target)
        if samples < 16:
            raise ValueError('Use at least 16 scan intervals')
        T6 = target @ np.linalg.inv(self.adapter)
        R, p = T6[:3, :3], T6[:3, 3]
        grid = np.linspace(self.limits[5, 0], self.limits[5, 1], samples+1)
        solutions = []
        for shoulder, elbow in product((1, -1), repeat=2):
            def branch(t):
                return self._branch(R, p, t, shoulder, elbow)

            def residual(t):
                result = branch(t)
                return np.nan if result is None else result[0]

            vals = np.array([residual(t) for t in grid])
            roots = list(grid[np.isfinite(vals) & (np.abs(vals) < 1e-11)])
            for i in range(samples):
                if np.isfinite(vals[i:i+2]).all() and vals[i]*vals[i+1] < 0:
                    try:
                        roots.append(brentq(residual, grid[i], grid[i+1], xtol=1e-13))
                    except ValueError:
                        pass  # an unreachable branch inside the interval
            # Also examine sampled local minima for roots with no sign change.
            for i in range(1, samples):
                if (np.isfinite(vals[i-1:i+2]).all() and abs(vals[i]) < 1e-3
                        and abs(vals[i]) < min(abs(vals[i-1]), abs(vals[i+1]))):
                    result = minimize_scalar(lambda t: residual(t)**2,
                                             bounds=(grid[i-1], grid[i+1]), method='bounded',
                                             options={'xatol': 1e-14})
                    if result.fun < 1e-18:
                        roots.append(result.x)
            for q6 in roots:
                result = branch(q6)
                if result is None or abs(result[0]) > 1e-8:
                    continue
                choices = [[v + k*2*np.pi for k in range(-2, 3)
                            if lo-1e-12 <= v+k*2*np.pi <= hi+1e-12]
                           for v, (lo, hi) in zip(result[1], self.limits)]
                for candidate in product(*choices):
                    q = np.clip(np.array(candidate), self.limits[:, 0], self.limits[:, 1])
                    error = pose_error(target, self.fk(q))
                    if (np.linalg.norm(error[:3]) < 1e-8 and np.linalg.norm(error[3:]) < 1e-8
                            and all(np.max(np.abs(q-other)) > 1e-6 for other in solutions)):
                        solutions.append(q)
        # Narrow reachable intervals near arm extension may be missed by a
        # coarse grid. Refine when empty; this still is not a completeness proof.
        if not solutions and samples < 5760:
            return self.ik_semi_analytic(target, samples=min(samples*4, 5760))
        return solutions

    @staticmethod
    def nearest(solutions, seed):
        if not solutions:
            raise ValueError('No verified in-limit candidate; refine scan or change target')
        # Physical bounded angles: do not wrap a discontinuous 2*pi move away.
        return min(solutions, key=lambda q: np.linalg.norm(q-np.asarray(seed))).copy()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('angles', nargs=6, type=float, help='Joint angles in degrees (ABB controller signs)')
    parser.add_argument('--ik', action='store_true', help='Find IK candidates for this FK pose')
    args = parser.parse_args()
    robot = Robot()
    q = np.deg2rad(args.angles)
    T, J, frames = robot.fk_jacobian(q)
    result = {'q_deg': args.angles, 'T_base_flange': (frames[-1] @ robot.flange).tolist(),
              'T_base_tcp': T.tolist(), 'J_tcp_linear_angular': J.tolist()}
    if args.ik:
        result['ik_candidates_deg'] = [np.rad2deg(s).tolist() for s in robot.ik_semi_analytic(T)]
    print(json.dumps(result, indent=2))
