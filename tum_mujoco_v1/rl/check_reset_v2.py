"""Validate upright preparation, seeded random resets and mirrored rollouts."""
import csv
import json
from pathlib import Path

import mujoco
import numpy as np

from gym_env import MotorcycleEnv
from suspension import Suspension

ROOT = Path(__file__).resolve().parents[1]


def inspect(env):
    sim = env.sim
    suspension = Suspension(sim.model).observe(sim.data)
    support = {'front':0., 'rear':0.}
    for i in range(sim.data.ncon):
        c = sim.data.contact[i]
        names = {sim.model.geom(c.geom1).name, sim.model.geom(c.geom2).name}
        if 'road' not in names:
            continue
        force = np.zeros(6)
        mujoco.mj_contactForce(sim.model, sim.data, i, force)
        for wheel in support:
            if wheel+'_wheel_collision' in names:
                support[wheel] += float(force[0])
    assert min(support.values()) > 0
    assert suspension['closure_error_m'] < 1e-4
    assert sim.reset_info['wheel_gap_matching_error_m'] < 1e-7
    assert not sim.data.warning.number.any()
    assert sim.observe().body_ground_contacts == 0
    return {'closure_error_m':suspension['closure_error_m'],
            'gap_error_m':sim.reset_info['wheel_gap_matching_error_m'],
            'support_N':support}


def trajectory(env, roll, steer, torque, duration=.5):
    obs, info = env.reset(seed=123, options={'roll_deg':roll, 'steer_deg':steer})
    diagnostics = inspect(env)
    rows = [info]
    for _ in range(round(duration/.01)):
        obs, reward, terminated, truncated, info = env.step(np.array([torque/10],dtype=np.float32))
        assert not terminated and not truncated
        rows.append(info)
    return rows, diagnostics


def main():
    output = ROOT/'results/rl_reset_v2'
    output.mkdir(exist_ok=True)
    print('Checking new initialization and mirrored trajectories...', flush=True)
    env = MotorcycleEnv(speed=4.,duration=5.)
    try:
        sim = env.sim
        assert int(sim.model.joint('root').type[0]) == int(mujoco.mjtJoint.mjJNT_FREE)
        assert sim.model.neq == 1
        assert not any('prepare_' in sim.model.joint(i).name for i in range(sim.model.njnt))
        seeded = []
        for seed in range(64):
            first, info = env.reset(seed=seed)
            position = sim.data.qpos.copy()
            velocity = sim.data.qvel.copy()
            diagnostics = inspect(env)
            # Perturb controller/tire history, then require an exact seeded reset.
            env.step(np.array([.025],dtype=np.float32))
            second, repeated = env.reset(seed=seed)
            np.testing.assert_array_equal(first, second)
            np.testing.assert_array_equal(position, sim.data.qpos)
            np.testing.assert_array_equal(velocity, sim.data.qvel)
            assert sim.tires.alpha_state == {'front':0., 'rear':0.}
            assert not sim.tires.held_force.any() and not sim.disturbance.any()
            assert env.last_torque == 0 and sim.data.time == 0
            seeded.append({'seed':seed,'roll_deg':float(np.degrees(info['roll_rad'])),
                           'steer_deg':float(np.degrees(info['steer_rad'])),**diagnostics})
        assert min(x['roll_deg'] for x in seeded)<0<max(x['roll_deg'] for x in seeded)
        assert min(x['steer_deg'] for x in seeded)<0<max(x['steer_deg'] for x in seeded)
        zero, _ = trajectory(env,0,0,0)
        assert max(abs(x['roll_rad']) for x in zero)<1e-8
        cases = {'upright_zero':zero}
        mirror_errors = {}
        for suffix,torque in [('zero_torque',0.),('signed_torque',.5)]:
            positive,_ = trajectory(env,1.,.25,torque)
            negative,_ = trajectory(env,-1.,-.25,-torque)
            cases['positive_'+suffix] = positive
            cases['negative_'+suffix] = negative
            maximum = 0.
            for a,b in zip(positive,negative):
                for key in ['roll_rad','roll_rate_rad_s','steer_rad','steer_rate_rad_s','yaw_rad','yaw_rate_rad_s','y_m']:
                    maximum=max(maximum,abs(a[key]+b[key]))
                maximum=max(maximum,abs(a['forward_speed_m_s']-b['forward_speed_m_s']))
            assert maximum<1e-6,(suffix,maximum)
            mirror_errors[suffix]=maximum
        for name,rows in cases.items():
            fields=sorted({key for row in rows for key in row})
            with (output/f'{name}.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
        report={'initialization':sim.initialization_info,'runtime_root_is_free':True,
                'runtime_equality_count':sim.model.neq,'seeded_reset_cases':len(seeded),
                'reset_samples':seeded,'max_reset_gap_error_m':max(x['gap_error_m'] for x in seeded),
                'max_reset_closure_error_m':max(x['closure_error_m'] for x in seeded),
                'mirrored_trajectory_max_error':mirror_errors,
                'upright_zero_max_roll_deg':float(np.degrees(max(abs(x['roll_rad']) for x in zero))),
                'physics_dt_s':sim.model.opt.timestep,'control_dt_s':sim.control_dt,
                'warnings':int(sim.data.warning.number.sum()),
                'scope':'Seed reproducibility, contact/linkage consistency and0.5s mirrored dynamics only. No RL training or robustness claim.'}
        (output/'check.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k!='reset_samples'},indent=2),flush=True)
    finally:
        env.close()


if __name__=='__main__':
    main()
