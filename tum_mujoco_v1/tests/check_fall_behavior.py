import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""Independent fall audit; production model and tire settings are unchanged."""
import csv,json,math,time,xml.etree.ElementTree as ET
from pathlib import Path
import mujoco,numpy as np
from tire_forces import ROOT,TireDynamics
from suspension import Suspension
OUT=ROOT/'results/fall_behavior_audit';OUT.mkdir(exist_ok=True)
base=mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'))
d=mujoco.MjData(base);s=Suspension(base)
for _ in range(round(5/base.opt.timestep)):s.step(d)
settled=d.qpos.copy()
groups=json.loads((ROOT/'configs/motorcycle.json').read_text())['groups']
cases=[('static_10',0,10,0,False,True),('static_30_normal_only',0,30,0,False,None),('rolling_1000_basic',10,0,1000,False,False),('rolling_1000_locked',10,0,1000,True,True),('rolling_1500',10,0,1500,False,True)]
summary={}
for name,speed,lean,torque,locked,effects in cases:
 tree=ET.parse(ROOT/'models/motorcycle_tire_forces.xml')
 if locked:
  ET.SubElement(tree.getroot().find('equality'),'joint',{'name':'audit_steer_lock','joint1':'steer','polycoef':'0 0 0 0 0','solref':'0.001 1','solimp':'.9999 .9999 .001'})
 m=mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'),assets={p.name:p.read_bytes() for p in (ROOT/'assets').rglob('*') if p.is_file()}) if locked else mujoco.MjModel.from_xml_path(str(ROOT/'models/motorcycle_tire_forces.xml'))
 d=mujoco.MjData(m);d.qpos[:]=settled
 if lean:
  q=np.array([math.cos(math.radians(lean)/2),math.sin(math.radians(lean)/2),0,0]);out=np.zeros(4);mujoco.mju_mulQuat(out,q,d.qpos[3:7]);d.qpos[3:7]=out
  mujoco.mj_forward(m,d)
  lows=[]
  for wheel in ['front_wheel','rear_wheel']:
   geom=m.geom(wheel+'_collision');rot=d.geom_xmat[geom.id].reshape(3,3);height=np.linalg.norm(rot[2,:]*geom.size)
   lows.append(d.geom_xpos[geom.id,2]-height)
  d.qpos[2]-=min(lows)
 d.qvel[0]=speed
 for wheel,group,suffix in [('front_wheel','Group_Front_wheel','FW'),('rear_wheel','Group_Rear_wheel','RW')]:d.qvel[m.joint(wheel+'_spin').dofadr[0]]=speed/groups[group]['r_'+suffix]
 mujoco.mj_forward(m,d)
 dynamics=Suspension(m) if effects is None else TireDynamics(m,equivalent_deformation=effects)
 chassis=m.body('chassis').id;sid=m.joint('steer').qposadr[0];rows=[];nextsample=0;start=time.perf_counter();stop=False;vel=np.zeros(6);contactforce=np.zeros(6)
 while d.time<8:
  phase=(d.time-1)/.2;env=.5*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0
  d.ctrl[:]=0;d.xfrc_applied[:]=0;d.xfrc_applied[chassis,3:]=torque*env*d.xmat[chassis].reshape(3,3)[:,0]
  dynamics.step(d)
  if d.warning.number.any() or not np.isfinite(d.qpos).all():raise RuntimeError(name+' numerical failure')
  if d.time>=nextsample:
   mujoco.mj_forward(m,d);w,x,y,z=d.xquat[chassis];roll=math.degrees(math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)))
   mujoco.mj_objectVelocity(m,d,mujoco.mjtObj.mjOBJ_BODY,chassis,vel,0)
   com=d.subtree_com[chassis];normal_mx=0.;fz=0.
   for i in range(d.ncon):
    c=d.contact[i]
    if c.efc_address<0:continue
    mujoco.mj_contactForce(m,d,i,contactforce)
    # road is geom1 for these explicit pairs; ground-normal force on wheel.
    sign=1 if m.geom(c.geom1).name=='road' else -1
    force=sign*contactforce[0]*c.frame[:3];fz+=force[2];normal_mx+=np.cross(c.pos-com,force)[0]
   rows.append({'time_s':float(d.time),'roll_deg':roll,'roll_rate_deg_s':math.degrees(float(vel[:3]@d.xmat[chassis].reshape(3,3)[:,0])),'steer_deg':math.degrees(float(d.qpos[sid])),'y_m':float(d.xpos[chassis,1]),'normal_Mx_about_COM_Nm':float(normal_mx),'normal_Fz_N':float(fz)})
   nextsample+=.02
   if abs(roll)>45:stop=True;break
 with (OUT/(name+'.csv')).open('w',newline='') as f:
  writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
 summary[name]={'speed_m_s':speed,'initial_lean_deg':lean,'peak_roll_torque_Nm':torque,'steering_locked':locked,'equivalent_effects':effects,'duration_s':float(d.time),'reached_45_deg':stop,'max_abs_roll_deg':max(abs(r['roll_deg']) for r in rows),'final_roll_deg':rows[-1]['roll_deg'],'max_abs_steer_deg':max(abs(r['steer_deg']) for r in rows),'initial_contact_Mx_about_COM_Nm':rows[0]['normal_Mx_about_COM_Nm'],'warnings':d.warning.number.tolist(),'wall_s':time.perf_counter()-start}
 (OUT/'summary.json').write_text(json.dumps(summary,indent=2));print(name,json.dumps(summary[name]),flush=True)
