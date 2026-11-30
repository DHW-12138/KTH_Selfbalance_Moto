import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Check the added equivalent tire constitutive effects and reset/liftoff."""
import json,math
import mujoco,numpy as np
from tire_forces import ROOT,TireDynamics
from tire_effects import lateral_stiffness,relaxation_length,relax_angle,equivalent_effects
cfg=json.loads((ROOT/'configs/tire_forces.json').read_text());groups=json.loads((ROOT/'configs/motorcycle.json').read_text())['groups'];result={}
for name,suffix in [('Group_Front_wheel','FW'),('Group_Rear_wheel','RW')]:
 g=groups[name];fz=g['Fz0_'+suffix];ky=lateral_stiffness(g,fz,suffix,0.)
 sigma=relaxation_length(ky,10,suffix,cfg)
 plus=equivalent_effects(g,fz,suffix,.1,0,0,10,cfg);minus=equivalent_effects(g,fz,suffix,-.1,0,0,10,cfg)
 assert plus[0]<0<minus[0] and abs(plus[0]+minus[0])<1e-9
 zero=equivalent_effects(g,fz,suffix,0,0,0,10,cfg);assert zero[0]==zero[2]==0 and zero[1]>0
 for alpha in [-.01,.01]:
  _,trail,residual=equivalent_effects(g,fz,suffix,0,alpha,0,10,cfg)
  mz=-trail*(-ky*alpha)+residual
  assert mz*alpha>0 # Restores heading: positive side slip corresponds to wheel heading to the right.
 static=equivalent_effects(g,fz,suffix,.1,.01,0,0,cfg);assert static==(0.,0.,0.)
 target=.02;tau=sigma/10
 assert abs(relax_angle(0,target,10,sigma,tau)-target*(1-math.exp(-1)))<1e-12
 full=relax_angle(0,target,10,sigma,.01);half=relax_angle(relax_angle(0,target,10,sigma,.005),target,10,sigma,.005);assert abs(full-half)<1e-12
 result[suffix]={'cornering_stiffness_N_rad':ky,'relaxation_length_at_10_m_s_m':sigma,'relaxation_time_s':tau,'camber_Fy_at_0_1rad_N':plus[0],'zero_slip_pneumatic_trail_m':zero[1]}
m=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'));d=mujoco.MjData(m);s=TireDynamics(m);d.qpos[2]+=2;s.alpha_state['front']=.1;s.step(d)
assert s.latest['front_tire_aligning_Mz_Nm']==s.latest['front_tire_Fy_N']==0 and s.alpha_state['front']==0
s.reset();assert all(v==0 for v in s.alpha_state.values())
(ROOT/'tire_effects_validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
