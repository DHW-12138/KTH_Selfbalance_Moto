"""Finite-horizon passive recovery map. No steering/speed/path controller.
Independent simulation workers reuse a single settled pose per timestep.
"""
from pathlib import Path
import argparse,csv,hashlib,json,math,time
from concurrent.futures import ProcessPoolExecutor,as_completed
import mujoco,numpy as np
from tire_forces import ROOT,TireDynamics
from suspension import Suspension
from crash_contact import crash_state
OUT=ROOT/'results/recovery_map'
_MODEL=None;_SETTLED=None;_GROUPS=None
COLUMNS=['time_s','roll_deg','roll_rate_deg_s','steer_deg','yaw_deg','yaw_rate_deg_s','speed_m_s','x_m','y_m','torque_Nm','lateral_force_N','body_ground_contacts','closure_error_m','front_Fz_N','front_Fx_N','front_Fy_N','rear_Fz_N','rear_Fx_N','rear_Fy_N','front_alpha_rad','rear_alpha_rad']

def prepare(scale):
 global _MODEL,_SETTLED,_GROUPS
 if _MODEL is not None and abs(_MODEL.opt.timestep-5e-5*scale)<1e-12:return
 _MODEL=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'))
 _MODEL.opt.timestep*=scale
 d=mujoco.MjData(_MODEL);s=Suspension(_MODEL)
 for _ in range(round(5/_MODEL.opt.timestep)):s.step(d)
 if d.warning.number.any():raise RuntimeError('Settling warnings')
 _SETTLED=d.qpos.copy();_GROUPS=json.loads((ROOT/'configs/motorcycle.json').read_text())['groups']

def assessment(rows,baseline=False):
 tail=[r for r in rows if r[0]>=rows[-1][0]-2]
 metrics={key:max(abs(r[index]) for r in tail) for key,index in [('roll_deg',1),('roll_rate_deg_s',2),('steer_deg',3),('yaw_rate_deg_s',5)]}
 upright=all(v<=.5 for v in metrics.values())
 # Do not call small but strongly growing baseline deviations stable.
 if baseline:
  early=max(abs(r[1]) for r in rows if r[0]<min(3,rows[-1][0]))
  if metrics['roll_deg']>max(.01,early*5):upright=False
 return upright,metrics

def run_case(job):
 try:return simulate(job)
 except Exception as exc:
  result=dict(job,status='numerical_error',error=str(exc))
  folder=OUT/job['id'];folder.mkdir(parents=True,exist_ok=True)
  (folder/'summary.json').write_text(json.dumps(result,indent=2))
  return result

def simulate(job):
 prepare(job.get('scale',1.));m=_MODEL
 d=mujoco.MjData(m);d.qpos[:]=_SETTLED;d.qvel[0]=job['speed']
 for wheel,group,suffix in [('front_wheel','Group_Front_wheel','FW'),('rear_wheel','Group_Rear_wheel','RW')]:d.qvel[m.joint(wheel+'_spin').dofadr[0]]=job['speed']/_GROUPS[group]['r_'+suffix]
 mujoco.mj_forward(m,d)
 tires=TireDynamics(m,update_steps=round(4/job.get('scale',1.)))
 chassis=m.body('chassis').id;steer=m.joint('steer').qposadr[0];vel=np.zeros(6)
 rows=[];nextsample=0.;impact=None;cross45=None;status=None;work=0.;max_util=0.;max_load=0.;min_load=math.inf;max_steer=0.;peak_time=0.;max_power=0.;net_external_work=0.;start=time.perf_counter()
 baseline=job['kind']=='baseline'
 target=job.get('horizon',24 if baseline else 12)
 while True:
  while d.time<target:
   phase=(d.time-1)/job['width'];pulse=.5*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0.
   torque=job['amplitude']*pulse if job['kind']=='roll' else 0.
   force=job['amplitude']*pulse if job['kind']=='lateral' else 0.
   d.ctrl[:]=0;d.xfrc_applied[:]=0
   d.xfrc_applied[chassis,1]=force
   d.xfrc_applied[chassis,3:]=torque*d.xmat[chassis].reshape(3,3)[:,0]
   tires.step(d)
   if d.warning.number.any() or not np.isfinite(d.qpos).all():raise RuntimeError('MuJoCo warning / nonfinite state')
   power=float(tires.held_force@d.qvel);work+=power*m.opt.timestep;max_power=max(max_power,power)
   # Generalized tire power contains Fx/Fy and intrinsic Mz, no normal/suspension.
   if d.time>=nextsample:
    mujoco.mj_forward(m,d);w,x,y,z=d.xquat[chassis]
    roll=math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)))
    yaw=math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_BODY,chassis,vel,0)
    rate=math.degrees(float(vel[:3]@d.xmat[chassis].reshape(3,3)[:,0]))
    yawrate=math.degrees(float(vel[2]));contacts,penetration=crash_state(m,d);obs=tires.observe(d)
    if abs(roll)>45 and cross45 is None:cross45=float(d.time)
    row=[float(d.time),roll,rate,math.degrees(float(d.qpos[steer])),yaw,yawrate,float(np.linalg.norm(d.qvel[:3])),float(d.xpos[chassis,0]),float(d.xpos[chassis,1]),torque,force,contacts,obs['closure_error_m']]
    for prefix in ['front','rear']:
     fz=obs[prefix+'_tire_normal_N'];fx=obs[prefix+'_tire_Fx_N'];fy=obs[prefix+'_tire_Fy_N'];row += [fz,fx,fy]
     util=math.hypot(fx,fy)/max(tires.cfg['friction_coefficient']*fz,1e-12)
     max_util=max(max_util,util);max_load=max(max_load,fz);min_load=min(min_load,fz)
    row += [obs['front_tire_alpha_rad'],obs['rear_tire_alpha_rad']]
    rows.append(row);nextsample+=.02;max_steer=max(max_steer,abs(row[3]))
    if contacts:
     impact=float(d.time);status='ground_contact';break
  if status:break
  upright,tail=assessment(rows,baseline)
  if upright:status='baseline_upright' if baseline else 'recovered';break
  if target<24:target=24;continue
  status='not_recovered_in_24s';break
 upright,tail=assessment(rows,baseline)
 folder=OUT/job['id'];folder.mkdir(parents=True,exist_ok=True)
 with (folder/'trajectory.csv').open('w',newline='') as f:
  writer=csv.writer(f);writer.writerow(COLUMNS);writer.writerows(rows)
 peak=max(rows,key=lambda r:abs(r[1]))
 s=dict(job,status=status,duration_s=float(d.time),first_ground_contact_s=impact,first_45_deg_s=cross45,max_abs_roll_deg=abs(peak[1]),peak_roll_time_s=peak[0],final_roll_deg=rows[-1][1],final_yaw_deg=rows[-1][4],final_y_m=rows[-1][8],final_speed_m_s=rows[-1][6],tail_metrics=tail,max_abs_steer_deg=max_steer,max_sampled_friction_utilization=max_util,max_sampled_wheel_load_N=max_load,min_sampled_wheel_load_N=min_load,max_closure_error_m=max(r[12] for r in rows),tire_net_mechanical_work_J=work,maximum_positive_tire_power_W=max_power,controller_input_Nm=0,warnings=d.warning.number.tolist(),physics_timestep_s=m.opt.timestep,pulse_impulse=job['amplitude']*job['width']/2,wall_s=time.perf_counter()-start)
 (folder/'summary.json').write_text(json.dumps(s,indent=2));return s

def identifier(speed,kind,amplitude,width,tag=''):
 return f'v{speed:g}_{kind}_{amplitude:g}_w{width:g}'+tag

def job(speed,kind,amp,width=.2,**kw):
 return dict(id=identifier(speed,kind,amp,width,kw.pop('tag','')),speed=speed,kind=kind,amplitude=amp,width=width,**kw)

def run_jobs(jobs,workers=2):
 pending=[];result=[]
 for j in jobs:
  file=OUT/j['id']/'summary.json'
  if file.exists():result.append(json.loads(file.read_text()))
  else:pending.append(j)
 with ProcessPoolExecutor(max_workers=workers) as pool:
  futures={pool.submit(run_case,j):j for j in pending}
  for future in as_completed(futures):
   s=future.result();result.append(s)
   print(json.dumps({k:s.get(k) for k in ['id','status','duration_s','max_abs_roll_deg','first_ground_contact_s']},ensure_ascii=False),flush=True)
 return result

def main():
 parser=argparse.ArgumentParser();parser.add_argument('--phase',choices=['grid','boundary','duration','checks'],default='grid');parser.add_argument('--workers',type=int,default=2);a=parser.parse_args();OUT.mkdir(exist_ok=True)
 hashes={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in ['configs/tire_forces.json','source_tire.py','models/motorcycle_tire_forces.xml']}
 manifest=OUT/'manifest.json'
 if manifest.exists() and json.loads(manifest.read_text())['hashes']!=hashes:raise RuntimeError('Model changed: choose a new output directory instead of reusing results.')
 manifest.write_text(json.dumps({'hashes':hashes,'criterion':'Last 2 seconds: |roll|, |roll rate|, |steer|, |yaw rate| each <=0.5 deg or deg/s; no chassis/rider ground contact. Does not require original path/yaw recovery. Baselines observed 24s, perturbations 12s extended to24s if unsettled. Ground contact stops screening.','pulse_start_s':1,'force_location':'chassis COM; roll torque follows local chassis X, lateral force world Y','no_controller':True},indent=2))
 if a.phase=='grid':
  jobs=[]
  for speed in range(1,11):
   jobs.append(job(speed,'baseline',0))
   jobs += [job(speed,'roll',amp) for amp in [20,200,1000,1500,3000]]
   jobs += [job(speed,'lateral',amp) for amp in [100,1000,4000,8000,16000]]
  run_jobs(jobs,a.workers)
 elif a.phase=='duration':
  jobs=[job(speed,kind,amp,.5) for speed in [8,9,10] for kind,levels in [('roll',[200,500,1000]),('lateral',[1000,4000,8000])] for amp in levels]
  run_jobs(jobs,a.workers)
 elif a.phase=='boundary':
  brackets=[]
  for speed in range(1,11):
   for kind in ['roll','lateral']:
    for width in [.2,.5]:
     files=list(OUT.glob(f'v{speed:g}_{kind}_*_w{width:g}/summary.json'))
     rows=sorted([json.loads(f.read_text()) for f in files if json.loads(f.read_text())['amplitude']>0],key=lambda x:x['amplitude'])
     for lo,hi in zip(rows,rows[1:]):
      if lo['status']=='recovered' and hi['status'] in ['ground_contact','not_recovered_in_24s']:brackets.append((speed,kind,width,lo['amplitude'],hi['amplitude']))
  for iteration in range(4):
   jobs=[job(v,k,round((lo+hi)/2,4),w) for v,k,w,lo,hi in brackets if (hi-lo)/max(lo,1)>.05]
   if not jobs:break
   mids=run_jobs(jobs,a.workers);updated=[]
   for v,k,w,lo,hi in brackets:
    mid=next((r for r in mids if r['speed']==v and r['kind']==k and r['width']==w),None)
    if mid is None:updated.append((v,k,w,lo,hi));continue
    if mid['status']=='recovered':lo=mid['amplitude']
    elif mid['status'] in ['ground_contact','not_recovered_in_24s']:hi=mid['amplitude']
    else:
     print('Unresolved boundary',mid['id'],mid['status'],flush=True)
     updated.append((v,k,w,lo,hi));continue
    updated.append((v,k,w,lo,hi))
   brackets=updated
  (OUT/'boundary_brackets.json').write_text(json.dumps([{'speed':v,'kind':k,'width':w,'largest_tested_recovered':lo,'smallest_tested_not_recovered':hi,'upper_status':json.loads((OUT/identifier(v,k,hi,w)/'summary.json').read_text())['status']} for v,k,w,lo,hi in brackets],indent=2))
 elif a.phase=='checks':
  brackets=json.loads((OUT/'boundary_brackets.json').read_text())
  jobs=[]
  for b in brackets:
   if b['speed'] in [8,9,10] and b['width']==.2:
    for amp in [b['largest_tested_recovered'],b['smallest_tested_not_recovered']]:
     jobs.append(job(b['speed'],b['kind'],amp,b['width'],scale=.5,horizon=24,tag='_refined') if b['kind']=='roll' else job(b['speed'],b['kind'],-amp,b['width'],horizon=24,tag='_mirror'))
  run_jobs(jobs,a.workers)
if __name__=='__main__':main()
