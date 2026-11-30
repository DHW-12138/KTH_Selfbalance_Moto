import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Check collision routing, mass invariance and completed impact runs."""
import csv,json
import mujoco,numpy as np
from tire_forces import ROOT
p=ROOT/'results/source_tire_crash'
m=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'))
ref=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_steering_rounded.xml'))
assert abs(sum(m.body_mass)-sum(ref.body_mass))<1e-10
assert np.allclose(m.body_inertia,ref.body_inertia)
proxies=[i for i in range(m.ngeom) if (m.geom(i).name or '').startswith('crash_')]
assert len(proxies)>=15
for i in proxies:
 assert m.geom_contype[i]==2 and m.geom_conaffinity[i]==0
 assert m.geom_condim[i]==3
assert m.geom_conaffinity[m.geom('road').id]&2
assert all(m.geom_contype[m.geom(w+'_collision').id]==1 and m.geom_conaffinity[m.geom(w+'_collision').id]==1 for w in ['front_wheel','rear_wheel'])
assert all(m.pair_dim==1)
summary={}
for folder in ['baseline','roll_1000','roll_1500','roll_1500_refined']:
 s=next(iter(json.loads((p/folder/'summary.json').read_text()).values()))
 assert not any(s['warnings'])
 assert not s['stopped']
 assert abs(s['simulated_duration_s']-s['requested_duration_s'])<.001
 summary[folder]=s
assert summary['baseline']['first_body_ground_contact_s'] is None
assert summary['roll_1000']['first_body_ground_contact_s'] is None
for key in ['roll_1500','roll_1500_refined']:
 s=summary[key]
 assert s['first_body_ground_contact_s'] is not None
 assert abs(s['final_roll_deg'])>70 and s['final_speed_m_s']<.1
 assert s['max_body_penetration_m']<.02
result={'mass_kg':float(sum(m.body_mass)),'collision_proxy_count':len(proxies),'mass_and_inertia_unchanged':True,'collision_routing_ground_only':True,'source_tire_wheel_contacts_normal_only':True,'large_pulse_ground_impact_reproduced_at_half_timestep':True,'first_impact_difference_s':abs(summary['roll_1500']['first_body_ground_contact_s']-summary['roll_1500_refined']['first_body_ground_contact_s']),'default_max_penetration_m':summary['roll_1500']['max_body_penetration_m'],'refined_max_penetration_m':summary['roll_1500_refined']['max_body_penetration_m']}
(p/'collision_validation.json').write_text(json.dumps(result,indent=2));print(result)
