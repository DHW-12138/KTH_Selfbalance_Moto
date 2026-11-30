import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Audit front-assembly topology and torque/angle control authority."""
import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from balance_env import BalanceEnv

OUT=Path(__file__).resolve().parents[1]/'results/balance_actuation'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    env=BalanceEnv(speed=8)
    m,d=env.model,env.data
    assert m.body_parentid[m.body('fork_upper').id]==m.body('chassis').id
    assert m.body_parentid[m.body('fork_lower').id]==m.body('fork_upper').id
    assert m.body_parentid[m.body('front_wheel').id]==m.body('fork_lower').id
    assert m.jnt_bodyid[m.joint('steer').id]==m.body('fork_upper').id
    assert m.actuator_trnid[env.actuator,0]==m.joint('steer').id
    assert m.actuator_gear[env.actuator,0]==1
    assert m.jnt_type[m.joint('root').id]==mujoco.mjtJoint.mjJNT_FREE
    original=d.qpos.copy()
    def wheel_heading():
        chassis=d.xmat[env.chassis].reshape(3,3)
        axis=chassis.T@d.xmat[m.body('front_wheel').id].reshape(3,3)[:,1]
        return math.atan2(-axis[0],axis[1])
    heading0=wheel_heading()
    d.qpos[env.steer.qposadr[0]]=.2
    mujoco.mj_forward(m,d)
    heading_change=wheel_heading()-heading0
    assert abs(heading_change)>.15
    d.qpos[:]=original
    mujoco.mj_forward(m,d)
    # The assignment above is only a kinematic audit, never a runtime controller.
    cases=[]
    for mode,sign in [('baseline',0),('torque',1),('torque',-1),('angle',1),('angle',-1)]:
        obs=env.reset(8)
        rows=[];peak_gap=0.;peak_fy=0.;peak_tau=0.;max_roll=0.;tracking=[]
        for i in range(2000):
            t=d.time
            active=.1<=t<.8
            target=sign*math.radians(.2) if active else 0.
            obs=env.step_angle(target) if mode=='angle' else env.step(sign*2. if active and mode=='torque' else 0.)
            diagnostic=env.tires.observe(d)
            peak_gap=max(peak_gap,diagnostic['closure_error_m'])
            peak_fy=max(peak_fy,abs(diagnostic['front_tire_Fy_N']))
            peak_tau=max(peak_tau,abs(obs.applied_steering_torque_Nm))
            max_roll=max(max_roll,abs(math.degrees(obs.roll_rad)))
            if mode=='angle' and .6<=t<.8:tracking.append(abs(obs.steer_rad-target))
            if i%10==0:
                rows.append({**obs.to_dict(),'target_steer_rad':target if mode=='angle' else None,
                             'front_Fy_N':diagnostic['front_tire_Fy_N'],'closure_error_m':diagnostic['closure_error_m']})
        name=f'{mode}_{sign:+d}'
        with (OUT/f'{name}.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        result={'case':name,'mode':mode,'sign':sign,'max_abs_steer_deg':max(abs(math.degrees(r['steer_rad'])) for r in rows),
                'max_abs_roll_deg':max_roll,'final_roll_deg':math.degrees(obs.roll_rad),
                'max_front_Fy_N':peak_fy,'peak_torque_Nm':peak_tau,'max_closure_error_m':peak_gap,
                'mean_late_tracking_error_deg':math.degrees(float(np.mean(tracking))) if tracking else None,
                'warnings':d.warning.number.tolist()}
        assert peak_gap<.005 and not d.warning.number.any()
        if mode!='baseline':
            assert result['max_abs_steer_deg']>.1
            assert peak_fy>1
            assert max_roll>.05
        if mode=='angle':assert result['mean_late_tracking_error_deg']<.1
        cases.append(result)
        print(json.dumps(result),flush=True)
    # Opposite steering inputs should produce opposite roll responses in this
    # particular short maneuver, not an assumed global feedback sign.
    for mode in ['torque','angle']:
        pair=[r for r in cases if r['mode']==mode]
        assert pair[0]['final_roll_deg']*pair[1]['final_roll_deg']<0
    env.reset(8)
    before=d.qpos.copy()
    try:env.step_angle(1.)
    except ValueError:pass
    else:raise AssertionError('Out-of-range angle accepted')
    assert np.array_equal(before,d.qpos)
    report={'physics_dt_s':m.opt.timestep,'control_dt_s':env.control_dt,
            'steering_axis_chassis':(d.xmat[env.chassis].reshape(3,3).T @ d.xaxis[env.steer.id]).tolist(),
            'front_wheel_heading_change_for_0_2rad_steer_rad':heading_change,
            'torque_actuator_verified':True,'front_assembly_topology_verified':True,
            'angle_servo_kp_Nm_rad':5000,'angle_servo_kd_Nm_s_rad':50,
            'torque_limit_Nm':env.torque_limit_Nm,'cases':cases,
            'scope':'Control authority and steering servo check only; no closed-loop balance controller tested.'}
    (OUT/'summary.json').write_text(json.dumps(report,indent=2))


if __name__=='__main__':main()
