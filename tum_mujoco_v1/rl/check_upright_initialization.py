"""Test an upright initialization candidate in memory without changing production reset."""
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from balance_env import BalanceEnv
from suspension import Suspension


def main():
    tree = ET.parse(ROOT/'models/motorcycle_tire_forces.xml')
    xml = tree.getroot()
    xml.find('compiler').set('meshdir', str(ROOT/'assets'))
    chassis = xml.find(".//body[@name='chassis']")
    chassis.remove(chassis.find('freejoint'))
    # Hold roll, yaw and lateral position during preparation, not during control.
    for name, kind, axis in [('audit_x','slide','1 0 0'),
                             ('audit_z','slide','0 0 1'),
                             ('audit_pitch','hinge','0 1 0')]:
        ET.SubElement(chassis, 'joint', name=name, type=kind, axis=axis, limited='false')
    fork = xml.find(".//body[@name='fork_upper']")
    fork.remove(fork.find("joint[@name='steer']"))
    actuators = xml.find("actuator")
    for actuator in list(actuators):
        if actuator.get("joint") == "steer":
            actuators.remove(actuator)
    model = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
    data = mujoco.MjData(model)
    suspension = Suspension(model)
    print('Testing constrained preparation with the runtime ellipsoid contacts...', flush=True)
    for _ in range(round(5/model.opt.timestep)):
        suspension.step(data)
    mujoco.mj_forward(model,data)
    assert not data.warning.number.any()
    preparation = suspension.observe(data)
    preparation['max_abs_generalized_velocity'] = float(np.max(np.abs(data.qvel)))
    assert preparation['max_abs_generalized_velocity'] < .001
    assert preparation['closure_error_m'] < 1e-4

    env = BalanceEnv(speed=4.)
    candidate = env.model.qpos0.copy()
    root = env.model.joint('root')
    address = root.qposadr[0]
    reference_chassis = model.body('chassis').id
    candidate[address:address+3] = data.xpos[reference_chassis]
    candidate[address+3:address+7] = data.xquat[reference_chassis]
    # Transfer scalar joint coordinates by name; do not assume index alignment.
    for i in range(env.model.njnt):
        joint = env.model.joint(i)
        if joint.name in ['root', 'steer']:
            continue
        reference = model.joint(joint.name)
        candidate[joint.qposadr[0]] = data.qpos[reference.qposadr[0]]
    candidate[env.steer.qposadr[0]] = 0.
    # Modify this diagnostic instance only; no source/model files are changed.
    env._settled = candidate
    initial = env.reset(4.)
    assert abs(initial.roll_rad) < 1e-10 and abs(initial.steer_rad) < 1e-10
    maximum_roll = abs(initial.roll_rad)
    for _ in range(500):
        obs = env.step(0.)
        maximum_roll = max(maximum_roll, abs(obs.roll_rad))
    result = {'production_reset_modified':False, 'production_model_modified':False,
              'preparation':preparation, 'candidate_initial':initial.to_dict(),
              'zero_torque_half_second':obs.to_dict(),
              'max_abs_roll_deg_half_second':math.degrees(maximum_roll),
              'warnings':int(env.data.warning.number.sum()),
              'note':'Preparation constraints exist only in a temporary in-memory model. The subsequent0.5s uses the original free model and Python tires. Exact symmetry is not evidence of self-stability; symmetric perturbations are needed for learning/evaluation.'}
    (ROOT/'results/rl_reset_audit/upright_candidate.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)


if __name__ == '__main__':
    main()
