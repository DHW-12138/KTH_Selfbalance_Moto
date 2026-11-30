"""Validate and summarize sampled finite-horizon recovery cases."""
import csv,json,math
from pathlib import Path
ROOT=Path(__file__).resolve().parent
P=ROOT/'results/recovery_map'

def collect():return [json.loads(f.read_text()) for f in P.glob('*/summary.json')]
def main():
 rows=[s for s in collect() if 1<=s['speed']<=10];valid=[];errors=[];long_load=[];soft_limit=[]
 for s in rows:
  if s['status']=='numerical_error':errors.append(s);continue
  assert s['controller_input_Nm']==0 and not any(s['warnings'])
  assert s['max_sampled_friction_utilization']<=1+1e-8
  trajectory=list(csv.DictReader((P/s['id']/'trajectory.csv').open()))
  assert all(math.isfinite(float(v)) for r in trajectory for v in r.values())
  assert all(float(r['torque_Nm'])==float(r['lateral_force_N'])==0 for r in trajectory if float(r['time_s'])>1+s['width']+.001)
  if s['status']=='recovered':
   assert s['first_ground_contact_s'] is None and all(v<=.5 for v in s['tail_metrics'].values())
  if s['status']=='ground_contact':assert s['first_ground_contact_s'] is not None
  if s['max_sampled_wheel_load_N']>5000:long_load.append(s['id'])
  if s['max_abs_steer_deg']>math.degrees(.65)+.5:soft_limit.append(s['id'])
  valid.append(s)
 fields=sorted(set(k for s in rows for k in s if k not in ['tail_metrics','warnings']))
 with (P/'all_cases.csv').open('w',newline='') as f:
  writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows({k:s.get(k,'') for k in fields} for s in rows)
 summary=[];nonmonotonic=[]
 for width in [.2,.5]:
  for speed in range(1,11):
   base=next((s for s in valid if s['speed']==speed and s['kind']=='baseline'),None)
   for kind in ['roll','lateral']:
    candidates=sorted([s for s in valid if s['speed']==speed and s['width']==width and s['kind']==kind and s['amplitude']>0 and s.get('scale',1)==1 and not s['id'].endswith('_long')],key=lambda x:x['amplitude'])
    if not candidates:continue
    recovered=[s['amplitude'] for s in candidates if s['status']=='recovered'];contact=[s['amplitude'] for s in candidates if s['status']=='ground_contact'];unresolved=[s['amplitude'] for s in candidates if s['status'] not in ['ground_contact','recovered']]
    transitions=[{'recovered':lo['amplitude'],'ground_contact':hi['amplitude']} for lo,hi in zip(candidates,candidates[1:]) if lo['status']=='recovered' and hi['status'] in ['ground_contact','not_recovered_in_24s']]
    if recovered and contact and max(recovered)>min(contact):nonmonotonic.append({'speed':speed,'kind':kind,'width':width})
    summary.append({'speed_m_s':speed,'kind':kind,'pulse_duration_s':width,'baseline_status':None if base is None else base['status'],'tested_recovered_peaks':recovered,'tested_ground_contact_peaks':contact,'unresolved_peaks':unresolved,'local_transition_brackets':transitions})
 outcome_groups={}
 for s in valid:
  if s['kind']!='baseline':outcome_groups.setdefault((s['speed'],s['kind'],abs(s['amplitude']),s['width']),[]).append(s)
 sensitive=[];consistent=[]
 for (speed,kind,amp,width),trials in outcome_groups.items():
  states={t['status'] for t in trials}
  detail={'speed':speed,'kind':kind,'amplitude':amp,'width':width,'trials':[{'id':t['id'],'status':t['status'],'scale':t.get('scale',1)} for t in trials]}
  if 'recovered' in states and len(states)>1:sensitive.append(detail)
  if len(trials)>1 and states=={'recovered'}:consistent.append(detail)
 checks=[]
 for s in valid:
  if s['id'].endswith(('_refined','_mirror','_long','_quarter')):
   base_id=f"v{s['speed']:g}_{s['kind']}_{abs(s['amplitude']):g}_w{s['width']:g}"
   base=next((x for x in valid if x['id']==base_id),None)
   if base:checks.append({'test':s['id'],'base':base_id,'status_agrees':s['status']==base['status'],'base_status':base['status'],'test_status':s['status'],'peak_roll_magnitude_difference_deg':abs(s['max_abs_roll_deg']-base['max_abs_roll_deg']),'body_contact_time_difference_s':None if base['first_ground_contact_s'] is None or s['first_ground_contact_s'] is None else abs(base['first_ground_contact_s']-s['first_ground_contact_s'])})
 result={'completed_cases':len(rows),'numerical_errors':errors,'all_recorded_states_finite':not errors,'all_zero_controller_and_pulse_removed':not errors,'friction_circle_at_sampled_times_passed':not errors,'ranges':summary,'nonmonotonic_sampled_sequences':nonmonotonic,'sensitivity_checks':checks,'outcome_sensitive_amplitudes':sensitive,'consistent_recovery_across_extra_trials':consistent,'cases_above_original_5000N_normal_force_bound':long_load,'cases_with_soft_steering_limit_exceedance':soft_limit,'warning':'Finite-horizon sampled recovery map of current adapted model, not real-vehicle limits. Geometry/normal contact/soft stops remain uncalibrated.'}
 (P/'range_summary.json').write_text(json.dumps(result,indent=2));print(json.dumps({'completed_cases':len(rows),'numerical_errors':len(errors),'ranges':summary,'sensitivity_checks':checks},indent=2))
if __name__=='__main__':main()
