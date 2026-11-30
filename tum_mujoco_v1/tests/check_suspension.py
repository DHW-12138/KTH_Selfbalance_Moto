import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Validate preload, closed-loop support, release response and timestep sensitivity."""
from pathlib import Path
import json
import mujoco
import numpy as np
from suspension import Suspension
ROOT=Path(__file__).resolve().parents[1]

def settle(dt=None):
    m=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_suspension.xml'))
    if dt:m.opt.timestep=dt
    d=mujoco.MjData(m);s=Suspension(m)
    mujoco.mj_forward(m,d)
    initial=s.observe(d)
    assert abs(initial['front_shock_spring_N']-s.cfg['front_preload_N'])<.01
    assert abs(initial['rear_shock_spring_N']-s.cfg['rear_preload_N'])<.1
    for _ in range(round(5/m.opt.timestep)):s.step(d)
    mujoco.mj_forward(m,d)
    assert not d.warning.number.any()
    assert np.max(np.abs(d.qvel))<.001
    forces=[]
    for i in range(d.ncon):
        f=np.zeros(6);mujoco.mj_contactForce(m,d,i,f);forces.append(float(f[0]))
    assert abs(sum(forces)-m.body_mass.sum()*9.81)<1
    return m,d,s,initial,sum(forces)

m,d,s,initial,support=settle();equilibrium=s.observe(d)
# Raise the supported motorcycle 10 mm and release; only this validation introduces a disturbance.
d.qpos[m.joint('root_z').qposadr[0]]+=.01
mujoco.mj_forward(m,d)
rows=[]
for i in range(round(8/m.opt.timestep)):
    s.step(d)
    if i%20==0:rows.append(s.observe(d))
mujoco.mj_forward(m,d);final=s.observe(d)
assert not d.warning.number.any() and np.isfinite(d.qpos).all()
assert np.max(np.abs(d.qvel))<.001
max_error=max(r['closure_error_m'] for r in rows)
assert max_error<.0001
excursions={}
for name in ['front','rear']:
    key=name+'_shock_length_m'
    excursions[name]=max(r[key] for r in rows)-min(r[key] for r in rows)
    assert excursions[name]>.001
    assert abs(final[key]-equilibrium[key])<.0001
    assert all(r[name+'_shock_damping_N']*r[name+'_shock_velocity_m_s']<=1e-9 for r in rows)
assert max(r['rocker_angle'] for r in rows)-min(r['rocker_angle'] for r in rows)>.001
m2,d2,s2,_,_=settle(m.opt.timestep/2);half=s2.observe(d2)
difference={n:abs(equilibrium[n]-half[n]) for n in ['front_shock_length_m','rear_shock_length_m']}
assert max(difference.values())<1e-5
report={'mass_kg':float(m.body_mass.sum()),'link_regularization_mass_kg':.002,
        'initial':initial,'equilibrium':equilibrium,'normal_support_N':support,
        'release_test_lift_m':.01,'shock_excursion_m':excursions,
        'release_max_closure_error_m':max_error,'release_final':final,
        'half_timestep_length_difference_m':difference,'warnings':d.warning.number.tolist(),
        'scope':'Native contact and planar constraint; validates suspension implementation, not MBSim equivalence or riding balance.'}
(ROOT/'suspension_validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
