"""Audit free-body settling and the velocity reset without changing the model."""
import csv
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import Suspension
from crash_contact import crash_state


def snapshot(model, source, label):
    # Evaluate a separate data object so measurement does not alter integration.
    data = mujoco.MjData(model)
    data.qpos[:] = source.qpos
    data.qvel[:] = source.qvel
    data.qacc_warmstart[:] = source.qacc_warmstart
    data.time = source.time
    mujoco.mj_forward(model, data)
    chassis = model.body('chassis').id
    w, x, y, z = data.xquat[chassis]
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(float(np.clip(2*(w*y-z*x), -1, 1)))
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_BODY, chassis, velocity, 0)
    p, q, r = data.xmat[chassis].reshape(3, 3).T @ velocity[:3]
    roll_rate = p + (q*math.sin(roll)+r*math.cos(roll))*math.tan(pitch)
    steer = model.joint('steer')
    support = {'front': 0., 'rear': 0.}
    for i in range(data.ncon):
        c = data.contact[i]
        names = {model.geom(c.geom1).name, model.geom(c.geom2).name}
        if 'road' not in names:
            continue
        force = np.zeros(6)
        mujoco.mj_contactForce(model, data, i, force)
        for wheel in support:
            if wheel+'_wheel_collision' in names:
                support[wheel] += float(force[0])
    suspension = Suspension(model).observe(data)
    return {'phase': label, 'time_s': float(data.time),
            'roll_deg': math.degrees(roll), 'roll_rate_deg_s': math.degrees(roll_rate),
            'steer_deg': math.degrees(float(data.qpos[steer.qposadr[0]])),
            'steer_rate_deg_s': math.degrees(float(data.qvel[steer.dofadr[0]])),
            'pitch_deg': math.degrees(pitch),
            'root_vertical_speed_m_s': float(data.qvel[2]),
            'max_abs_generalized_velocity': float(np.max(np.abs(data.qvel))),
            'front_support_N': support['front'], 'rear_support_N': support['rear'],
            'front_shock_velocity_m_s': suspension['front_shock_velocity_m_s'],
            'rear_shock_velocity_m_s': suspension['rear_shock_velocity_m_s'],
            'closure_error_m': suspension['closure_error_m'],
            'body_ground_contacts': crash_state(model, data)[0],
            'warnings': int(source.warning.number.sum())}


def main():
    output = ROOT/'results/rl_reset_audit'
    output.mkdir(exist_ok=True)
    model = mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'))
    data = mujoco.MjData(model)
    suspension = Suspension(model)
    # Reproduce BalanceEnv's first reset: five seconds with suspension only.
    checkpoints = {0, 10000, 20000, 40000, 60000, 80000, 100000}
    rows = [snapshot(model, data, 'settling')]
    print('Auditing five-second free-body initialization...', flush=True)
    for i in range(1, 100001):
        suspension.step(data)
        assert not data.warning.number.any()
        if i in checkpoints:
            rows.append(snapshot(model, data, 'settling'))
    cached_qpos = data.qpos.copy()
    before = rows[-1]
    # Reproduce current pose caching, velocity clearing and initial wheel speed.
    mujoco.mj_resetData(model, data)
    data.qpos[:] = cached_qpos
    data.qvel[0] = 4.
    groups = json.loads((ROOT/'configs/motorcycle.json').read_text())['groups']
    for wheel, group, suffix in [('front_wheel', 'Group_Front_wheel', 'FW'),
                                 ('rear_wheel', 'Group_Rear_wheel', 'RW')]:
        joint = model.joint(wheel+'_spin')
        data.qvel[joint.dofadr[0]] = 4./groups[group]['r_'+suffix]
    after = snapshot(model, data, 'after_current_reset')
    rows.append(after)
    assert before['roll_deg'] == after['roll_deg']
    assert before['steer_deg'] == after['steer_deg']
    with (output/'initialization.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader();writer.writerows(rows)
    result = {'before_velocity_clear': before, 'after_current_reset': after,
              'weight_N': float(model.body_mass.sum()*9.81),
              'physics_dt_s': model.opt.timestep, 'model_modified': False,
              'note': 'Snapshots use separate MjData. Initialization uses suspension/native normal contact only, not the Python lateral tire forces. Max generalized velocity mixes units and is diagnostic only.'}
    (output/'check.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
