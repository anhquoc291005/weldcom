#!/usr/bin/env python3
"""Reproduce analytical/MuJoCo comparisons and export reviewable calculations."""
import argparse
import copy
import csv
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/weldcom-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from dynamics import LagrangeModel, inertia_matrix, rpy_rotation

ROOT = Path(__file__).resolve().parent
HOME = np.deg2rad([0,30,-60,0,-90,0])
VELOCITY = np.array([.2,-.15,.1,.25,-.2,.3])
ACCELERATION = np.array([.3,-.2,.15,-.1,.25,-.3])


def jsonable(value):
    if isinstance(value, np.ndarray): return value.tolist()
    if isinstance(value, np.generic): return value.item()
    if isinstance(value, dict): return {k:jsonable(v) for k,v in value.items()}
    if isinstance(value, list): return [jsonable(v) for v in value]
    return value


def save_json(path, value):
    path.write_text(json.dumps(jsonable(value), ensure_ascii=False, indent=2)+'\n')


class MuJoCoReference:
    def __init__(self, path):
        self.model = mujoco.MjModel.from_xml_path(str(path))
        # Compare unconstrained rigid-body equations, even for original scenes.
        self.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT)
        self.data = mujoco.MjData(self.model)
        self.qa = np.array([self.model.joint(f'joint{i}').qposadr[0] for i in range(1,7)])
        self.va = np.array([self.model.joint(f'joint{i}').dofadr[0] for i in range(1,7)])

    def evaluate(self, q, v, a):
        m,d = self.model,self.data
        mujoco.mj_resetData(m,d)
        d.qpos[self.qa], d.qvel[self.va] = q,v
        mujoco.mj_forward(m,d)
        M = np.zeros((m.nv,m.nv))
        mujoco.mj_fullM(m,d,M)
        bias, passive = d.qfrc_bias[self.va].copy(),d.qfrc_passive[self.va].copy()
        d.qacc[:] = 0
        d.qacc[self.va] = a
        mujoco.mj_inverse(m,d)
        return dict(M=M[np.ix_(self.va,self.va)], bias=bias, passive=passive,
                    tau=d.qfrc_inverse[self.va].copy())


def maxabs(value):
    return float(np.max(np.abs(value)))


def validate_model(name, out):
    analytic = LagrangeModel(name)
    ref = MuJoCoReference(ROOT/'inputs'/f'{name}.xml')
    # Record the small tensor change from MuJoCo's principal-axis conversion.
    # Keep the primary analytical path on the original URDF tensors.
    compiled = copy.deepcopy(analytic)
    inertia_conversion = {}
    for body in compiled.bodies:
        bid = ref.model.body(body['name']).id
        rotation = np.zeros(9)
        mujoco.mju_quat2Mat(rotation, ref.model.body_iquat[bid])
        rotation = rotation.reshape(3,3)
        tensor = rotation@np.diag(ref.model.body_inertia[bid])@rotation.T
        origin_rotation = rpy_rotation(body['inertial_rpy'])
        original = origin_rotation@inertia_matrix(body['inertia'])@origin_rotation.T
        inertia_conversion[body['name']] = maxabs(tensor-original)
        body['inertia'] = [tensor[0,0],tensor[1,1],tensor[2,2],tensor[0,1],tensor[0,2],tensor[1,2]]
        body['inertial_rpy'] = [0,0,0]
    rng = np.random.default_rng(20261205)
    # Repeatable states, inside angle limits; includes nonzero velocities/accelerations.
    qs = [HOME, np.zeros(6)] + list(rng.uniform(-1.2,1.2,(50,6)))
    stats = dict(states=len(qs), max_M_error_kg_m2=0., max_bias_error_Nm=0.,
        max_inverse_error_Nm=0., max_forward_error_rad_s2=0.,
        max_gravity_error_Nm=0., max_rigid_inverse_error_Nm=0.,
        max_skew_identity_error=0., max_power_identity_error_W=0.,
        max_symmetry_error=0., max_passive_error_Nm=0., max_compiled_tensor_inverse_error_Nm=0.,
        minimum_mass_eigenvalue_kg_m2=float('inf'))
    rows=[]
    for index,q in enumerate(qs):
        v,a = (VELOCITY,ACCELERATION) if index==0 else (rng.uniform(-.6,.6,6),rng.uniform(-.8,.8,6))
        result = analytic.evaluate(q,v,a)
        reference = ref.evaluate(q,v,a)
        static = ref.evaluate(q,np.zeros(6),np.zeros(6))
        errors = dict(max_M_error_kg_m2=maxabs(result['M_effective']-reference['M']),
            max_bias_error_Nm=maxabs(result['c']+result['g']-reference['bias']),
            max_inverse_error_Nm=maxabs(result['tau']-reference['tau']),
            max_gravity_error_Nm=maxabs(result['g']-static['bias']))
        errors['max_compiled_tensor_inverse_error_Nm'] = maxabs(compiled.evaluate(q,v,a)['tau']-reference['tau'])
        errors['max_passive_error_Nm'] = maxabs(reference['passive']+result['damping'])
        m,d=ref.model,ref.data
        ref.evaluate(q,v,a)
        d.qfrc_applied[ref.va]=result['tau']
        mujoco.mj_forward(m,d)
        errors['max_forward_error_rad_s2']=maxabs(d.qacc[ref.va]-a)
        rotor,damping=m.dof_armature.copy(),m.dof_damping.copy()
        m.dof_armature[:]=0; m.dof_damping[:]=0
        rigid=ref.evaluate(q,v,a)
        errors['max_rigid_inverse_error_Nm']=maxabs(result['tau_rigid']-rigid['tau'])
        m.dof_armature[:]=rotor; m.dof_damping[:]=damping
        Mdot=np.einsum('kij,k->ij',result['dM'],v)
        skew=Mdot-2*result['C']
        errors['max_skew_identity_error']=maxabs(skew+skew.T)
        kinetic_rate=v@result['M_effective']@a + .5*v@Mdot@v
        errors['max_power_identity_error_W']=abs(v@result['tau']-(kinetic_rate+result['g']@v+v@analytic.damping@v))
        errors['max_symmetry_error']=maxabs(result['M']-result['M'].T)
        for key,value in errors.items():stats[key]=max(stats[key],value)
        stats['minimum_mass_eigenvalue_kg_m2']=min(stats['minimum_mass_eigenvalue_kg_m2'],
                                                float(np.linalg.eigvalsh(result['M'])[0]))
        rows.append(dict(state=index,**errors))
    with (out/f'{name}_validation.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    # Independent finite differences validate the analytical derivatives.
    M,g,dM,U,records=analytic.mass_gravity(HOME,details=True)
    differences=[]
    for eps in [1e-3,1e-4,1e-5,1e-6]:
        fdM=np.zeros((6,6,6));fdg=np.zeros(6)
        for k in range(6):
            delta=np.eye(6)[k]*eps
            plus=analytic.mass_gravity(HOME+delta,derivatives=False)
            minus=analytic.mass_gravity(HOME-delta,derivatives=False)
            fdM[k]=(plus[0]-minus[0])/(2*eps)
            fdg[k]=(plus[3]-minus[3])/(2*eps)
        differences.append(dict(step_rad=eps,M_derivative_error=maxabs(fdM-dM),
                                potential_gradient_error_Nm=maxabs(fdg-g)))
    stats['finite_difference_checks']=differences
    detailed=analytic.evaluate(HOME,VELOCITY,ACCELERATION)
    detailed.update(q_rad=HOME,q_deg=np.rad2deg(HOME),qdot_rad_s=VELOCITY,
                    qddot_rad_s2=ACCELERATION,per_body=records,
                    mujoco=ref.evaluate(HOME,VELOCITY,ACCELERATION))
    # External wrench acts ON the robot at TCP, expressed in the world frame.
    F=np.array([10.,0.,0.,0.,0.,0.])
    J=analytic.point_jacobian(HOME,[0,0,.18])
    external=J.T@F
    m,d=ref.model,ref.data
    ref.evaluate(HOME,VELOCITY,ACCELERATION)
    flange=m.body('xMateSR5_link6').id
    point=d.xpos[flange]+d.xmat[flange].reshape(3,3)@np.array([0,0,.18])
    mujoco.mj_applyFT(m,d,F[:3],F[3:],point,flange,d.qfrc_applied)
    stats['external_wrench_mapping_error_Nm']=maxabs(d.qfrc_applied[ref.va]-external)
    d.qfrc_applied[ref.va]+=detailed['tau']-external
    mujoco.mj_forward(m,d)
    stats['external_wrench_forward_error_rad_s2']=maxabs(d.qacc[ref.va]-ACCELERATION)
    detailed['external_wrench_example']=dict(wrench_world_N_Nm=F,
        point_in_flange_m=[0,0,.18],JT_F_Nm=external,
        motor_torque_with_force_Nm=detailed['tau']-external)
    tolerances = dict(max_M_error_kg_m2=2e-7, max_bias_error_Nm=2e-7,
        max_inverse_error_Nm=2e-7, max_rigid_inverse_error_Nm=2e-7,
        max_forward_error_rad_s2=2e-6, max_gravity_error_Nm=1e-10,
        max_compiled_tensor_inverse_error_Nm=1e-10,
        max_passive_error_Nm=1e-10,
        max_skew_identity_error=1e-10, max_power_identity_error_W=1e-10,
        max_symmetry_error=1e-10)
    stats['compiled_inertia_tensor_change_kg_m2'] = inertia_conversion
    stats['acceptance_tolerances'] = tolerances
    stats['passed']=bool(all(stats[key]<limit for key,limit in tolerances.items())
        and stats['minimum_mass_eigenvalue_kg_m2']>0
        and min(x['M_derivative_error'] for x in differences)<1e-7
        and min(x['potential_gradient_error_Nm'] for x in differences)<1e-6
        and stats['external_wrench_mapping_error_Nm']<1e-8
        and stats['external_wrench_forward_error_rad_s2']<2e-6)
    save_json(out/f'{name}_example.json',detailed)
    np.savetxt(out/f'{name}_M.csv',detailed['M'],delimiter=',',header='Rigid-body M, kg.m^2, URDF joint order')
    np.savetxt(out/f'{name}_C.csv',detailed['C'],delimiter=',',header='Christoffel C, N.m.s/rad, URDF joint order')
    return stats


def trajectory(kind,out):
    raw=np.loadtxt(ROOT/'inputs'/f'{kind}_trajectory.csv',delimiter=',',skiprows=1)
    t,q=raw[:,0],raw[:,1:7]
    assert np.all(np.diff(t)>0) and np.all(np.isfinite(raw))
    v=np.gradient(q,t,axis=0,edge_order=2)
    a=np.gradient(v,t,axis=0,edge_order=2)
    analytic=LagrangeModel('torch')
    ref=MuJoCoReference(ROOT/'inputs/torch.xml')
    rows=[];torques=[];errors=[]
    for time,qi,vi,ai in zip(t,q,v,a):
        result=analytic.evaluate(qi,vi,ai)
        mj=ref.evaluate(qi,vi,ai)
        row=[time,*qi,*vi,*ai]
        for key in ['inertial','c','g','rotor','damping','tau']: row.extend(result[key])
        row.extend(mj['tau']);row.extend(result['tau']-mj['tau'])
        rows.append(row);torques.append(result['tau']);errors.append(result['tau']-mj['tau'])
    tau=np.array(torques);err=np.array(errors)
    fields=['time_s']
    for prefix in ['q_rad','qdot_rad_s','qddot_rad_s2','M_qddot_Nm','c_Nm','g_Nm',
                   'armature_qddot_Nm','damping_qdot_Nm','tau_lagrange_Nm','tau_mujoco_Nm','error_Nm']:
        fields.extend(f'{prefix}_{j}' for j in range(1,7))
    with (out/f'{kind}_torques.csv').open('w') as f:
        writer=csv.writer(f);writer.writerow(fields);writer.writerows(rows)
    fig,axs=plt.subplots(3,2,figsize=(10,7),sharex=True,layout='constrained')
    for j,ax in enumerate(axs.flat):
        ax.plot(t,tau[:,j],label='Lagrange',linewidth=1.5)
        stride=max(1,len(t)//30)
        ax.plot(t[::stride],(tau-err)[::stride,j],'.',color='#c94b37',label='MuJoCo',markersize=3)
        ax.set_title(f'Khớp {j+1}');ax.set_ylabel('Mômen (N.m)');ax.grid(alpha=.25)
    axs[0,0].legend(fontsize=8)
    for ax in axs[-1]:ax.set_xlabel('Thời gian (s)')
    fig.suptitle('Mômen yêu cầu từ quỹ đạo mẫu – '+('hàn thẳng phôi T' if kind=='tee' else 'đường chữ V'))
    fig.savefig(out/f'{kind}_torques.png',dpi=170);plt.close(fig)
    limits=ref.model.actuator_ctrlrange[:,1]
    summary=dict(samples=len(t),duration_s=t[-1]-t[0],max_comparison_error_Nm=maxabs(err),
        peak_abs_torque_Nm=np.max(np.abs(tau),axis=0),effort_limits_from_model_Nm=limits,
        samples_over_model_effort=int(np.count_nonzero(np.any(np.abs(tau)>limits,axis=1))),
        derivative_method='numpy.gradient twice, actual time vector, edge_order=2; estimates from discrete IK samples, not a smooth motion command',
        source='inputs/'+kind+'_trajectory.csv',passed=bool(maxabs(err)<1e-8))
    save_json(out/f'{kind}_summary.json',summary)
    return summary


def compare_originals(workspace):
    paths=dict(bare='sr5_mujoco/generated/sr5_robot_only.xml',
        torch='sr5_mujoco/generated/sr5_scene.xml',camera='sr5_camera_scan/generated/tee_scene.xml')
    result={}
    for name,path in paths.items():
        old=MuJoCoReference(workspace/path).evaluate(HOME,VELOCITY,ACCELERATION)
        new=MuJoCoReference(ROOT/'inputs'/f'{name}.xml').evaluate(HOME,VELOCITY,ACCELERATION)
        errors={key:maxabs(old[key]-new[key]) for key in old}
        assert max(errors.values())<1e-10
        result[name]=errors
    return result


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--workspace',type=Path,help='Also verify copies against the full existing scenes')
    args=parser.parse_args()
    out=ROOT/'results';out.mkdir(exist_ok=True)
    summary=dict(mujoco_version=mujoco.__version__,models={},trajectories={})
    for name in ['bare','torch','camera']:
        summary['models'][name]=validate_model(name,out)
        print(name,summary['models'][name]['passed'],flush=True)
    for kind in ['tee','v_path']:
        summary['trajectories'][kind]=trajectory(kind,out)
        print(kind,summary['trajectories'][kind]['max_comparison_error_Nm'],flush=True)
    if args.workspace: summary['original_scene_comparison']=compare_originals(args.workspace.resolve())
    summary['passed']=all(v['passed'] for section in ['models','trajectories'] for v in summary[section].values())
    save_json(out/'validation_summary.json',summary)
    if not summary['passed']:raise SystemExit('Dynamics verification failed')
    print('All dynamics checks passed: '+str(out/'validation_summary.json'))


if __name__=='__main__':main()
