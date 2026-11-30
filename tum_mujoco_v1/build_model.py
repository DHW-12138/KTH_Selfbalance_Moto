"""Generate a visualization-only MJCF from editable, source-labelled parameters."""
from pathlib import Path
import argparse, copy, json, math, xml.etree.ElementTree as ET
import numpy as np
ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--dynamic', action='store_true', help='Also build a rigid, passive wheel-contact test model.')
parser.add_argument('--suspension', action='store_true', help='Also build front spring/damper and rear closed-linkage models.')
parser.add_argument('--steering', action='store_true', help='Also build the free-chassis torque-driven steering model.')
args = parser.parse_args()
args.suspension = args.suspension or args.steering
args.dynamic = args.dynamic or args.suspension
P = json.loads((ROOT/'configs/motorcycle.json').read_text())
def vec(v): return ' '.join(f'{float(x):.10g}' for x in np.asarray(v).ravel())
def ry(a): return np.array([[math.cos(a),0,math.sin(a)],[0,1,0],[-math.sin(a),0,math.cos(a)]])
def quat(a): return [math.cos(a/2),0,math.sin(a/2),0]
def el(parent, tag, **attrs): return ET.SubElement(parent,tag,{k:str(v) for k,v in attrs.items()})
def body(parent,name,pos,angle=0): return el(parent,'body',name=name,pos=vec(pos),quat=vec(quat(angle)))
def inertia(b,m,I,pos=(0,0,0),rotation=None):
 I=np.array(I).reshape(3,3)
 if rotation is not None: I=rotation@I@rotation.T
 el(b,'inertial',mass=m,pos=vec(pos),fullinertia=vec([I[0,0],I[1,1],I[2,2],I[0,1],I[0,2],I[1,2]]))
def capsule(b,name,a,z,r=.025,color='0.25 0.30 0.36 1'):
 el(b,'geom',name=name,type='capsule',fromto=vec([*a,*z]),size=r,rgba=color)
def torus(name,r,rc):
 # Source wheel cross-section geometry; rotation axis y.
 n,k=64,16; vertices=[];faces=[]
 for i in range(n):
  a=2*math.pi*i/n
  for j in range(k):
   q=2*math.pi*j/k;rho=r-rc+rc*math.cos(q)
   vertices.append((rho*math.cos(a),rc*math.sin(q),rho*math.sin(a)))
 for i in range(n):
  for j in range(k):
   a=i*k+j;b=((i+1)%n)*k+j;c=((i+1)%n)*k+(j+1)%k;d=i*k+(j+1)%k
   faces.extend([(a,b,c),(a,c,d)])
 with (ROOT/'assets'/f'{name}.obj').open('w') as f:
  for v in vertices:f.write('v '+vec(v)+'\n')
  for v in faces:f.write('f '+' '.join(str(x+1) for x in v)+'\n')
def wheel(parent,name,position,angle,group,suffix):
 b=body(parent,name,position,angle);inertia(b,group[f'm_{suffix}'],group[f'T_{suffix}'])
 el(b,'joint',name=name+'_spin',type='hinge',axis='0 1 0',limited='false')
 el(b,'geom',name=name+'_tire',type='mesh',mesh=name+'_tire',rgba='0.045 0.05 0.065 1')
 el(b,'geom',name=name+'_rim',type='cylinder',size=vec([group[f'r_rim_{suffix}']*.90,.018]),quat=vec([math.sqrt(.5),math.sqrt(.5),0,0]),rgba='0.62 0.68 0.74 1')
 for j in range(8):
  a=j*math.pi/4;r=group[f'r_rim_{suffix}']*.82
  capsule(b,f'{name}_spoke_{j}',[0,-.026,0],[r*math.cos(a),-.026,r*math.sin(a)],.006,'0.88 0.9 0.92 1')
 el(b,'site',name=name+'_axle',size='.018',rgba='0.2 0.8 1 1');return b
G=P['groups'];f=G['Group_Frame'];u=G['Group_Front_fork'];s=G['Group_swingarm'];fw=G['Group_Front_wheel'];rw=G['Group_Rear_wheel'];a=P['geometry']['caster_angle_rad'];R=ry(a)
x=ET.Element('mujoco',model='TUM motorcycle — parameter and visualization v1')
el(x,'compiler',angle='radian',meshdir='../assets',inertiafromgeom='false')
el(x,'option',gravity='0 0 -9.81',timestep='.001')
default=el(x,'default');el(default,'geom',contype='0',conaffinity='0',group='1');el(default,'joint',damping='0',stiffness='0')
visual=el(x,'visual');el(visual,'global',offwidth='1400',offheight='900');el(visual,'headlight',ambient='.4 .4 .4',diffuse='.7 .7 .7')
asset=el(x,'asset')
for name,group,suffix in [('front_wheel',fw,'FW'),('rear_wheel',rw,'RW')]:
 torus(name,group[f'r_{suffix}'],group[f'rc_{suffix}']);el(asset,'mesh',name=name+'_tire',file=name+'.obj')
el(asset,'texture',name='ground',type='2d',builtin='checker',rgb1='.12 .15 .20',rgb2='.18 .22 .28',width='512',height='512')
el(asset,'material',name='ground',texture='ground',texrepeat='4 4',reflectance='.08')
w=el(x,'worldbody');el(w,'light',pos='0 -2 4',dir='0 0 -1',directional='true');el(w,'geom',name='road',type='plane',size='4 4 .1',material='ground',group='0')
c=body(w,'chassis',[0,0,-f['z0_I_Road'][2]]);el(c,'freejoint',name='root');inertia(c,f['m_Frame'],f['T_Frame'],-np.array(f['point_for_kin']))
# Coordinates in this body are relative to source point_for_kin.
head=np.array(f['steering_head']);pivot=np.array(f['axis_swingarm']);rear=pivot-np.array(s['frame_axis'])+np.array(s['wheel_axis_rear'])
front=head+np.array(u['CG_upper_fork'])+np.array(u['fork_joint'])-np.array(u['joint_fork'])+np.array(u['Wheel_Center'])
for i,(v,z) in enumerate([(pivot,head),(pivot,[-.38,0,.22]),([-.38,0,.22],head),([-.38,0,.22],[.15,0,.24]),([.15,0,.24],head)]):capsule(c,'frame_tube_'+str(i),v,z,.027)
el(c,'geom',name='frame_cover',type='box',pos='0 0 .07',size='.18 .105 .13',rgba='.06 .38 .52 1')
el(c,'geom',name='seat',type='box',pos='-.27 0 .28',size='.22 .12 .045',rgba='.12 .13 .15 1')
if P.get('rider_enable',True):
 
   lo=body(c,'rider_lower',f['CG_lower_body']);inertia(lo,f['m_lower_body'],f['T_lower_body']);el(lo,'geom',name='rider_hips',type='ellipsoid',size='.13 .13 .09',rgba='.82 .54 .25 1')
   r30=ry(math.pi/6);up=body(lo,'rider_upper',[0,0,0],math.pi/6);inertia(up,f['m_upper_body'],f['T_upper_body'],-np.array(f['joint_rider']),r30)
   # Fixed rider geometry follows source torso pose, not an extra controlled joint.
   com=-np.array(f['joint_rider']);el(up,'geom',name='rider_torso',type='ellipsoid',pos=vec(com),size='.115 .15 .22',rgba='.85 .58 .28 .8');el(up,'geom',name='rider_head',type='sphere',pos=vec(com+[0,0,.3]),size='.09',rgba='.92 .76 .57 1')
for name,key in [('trim_mass','m_trim_mass'),('pack_bag_le','m_pack_bag'),('pack_bag_ri','m_pack_bag')]:
 if f[key]>0:
  b=body(c,name,f['CG_trim_mass'] if name=='trim_mass' else f[name]);inertia(b,f[key],f['T_trim_mass' if name=='trim_mass' else 'T_pack_bag']);el(b,'geom',type='box',size='.07 .07 .07',rgba='.4 .4 .5 1')
upper=body(c,'fork_upper',head,a);el(upper,'joint',name='steer',type='hinge',axis='0 0 1',range=vec(P['visual_limits']['steer_rad']))
inertia(upper,u['m_upper_fork'],u['T_upper_fork'],R.T@np.array(u['CG_upper_fork']))
handle=R.T@np.array([.025,0,.173]);capsule(upper,'handlebar',handle+[0,-.22,0],handle+[0,.22,0],.018,'0.8 .84 .87 1')
capsule(upper,'handlebar_stem',[0,0,0],handle,.018,'0.72 .76 .8 1')
lj=R.T@(np.array(u['CG_upper_fork'])+np.array(u['fork_joint']))
for side in [-1,1]:capsule(upper,'upper_fork_'+str(side),[0,side*.075,0],lj+[0,side*.075,0],.025,'0.72 .76 .8 1')
lower=body(upper,'fork_lower',lj);el(lower,'joint',name='front_susp',type='slide',axis='0 0 1',range=vec(P['visual_limits']['front_susp_m']))
inertia(lower,u['m_lower_fork'],u['T_lower_fork'],-R.T@np.array(u['joint_fork']))
wp=R.T@(np.array(u['Wheel_Center'])-np.array(u['joint_fork']))
for side in [-1,1]:capsule(lower,'lower_fork_'+str(side),[0,side*.075,0],wp+[0,side*.075,0],.03,'0.2 .23 .28 1')
wheel(lower,'front_wheel',wp,-a,fw,'FW')
sw=body(c,'swingarm',pivot);el(sw,'joint',name='rear_susp',type='hinge',axis='0 1 0',range=vec(P['visual_limits']['rear_susp_rad']));inertia(sw,s['m_swingarm'],s['T_swingarm'],-np.array(s['frame_axis']))
rp=np.array(s['wheel_axis_rear'])-np.array(s['frame_axis'])
for side in [-1,1]:capsule(sw,'swingarm_'+str(side),[0,side*.08,0],rp+[0,side*.08,0],.027,'0.44 .48 .54 1')
wheel(sw,'rear_wheel',rp,0,rw,'RW')
el(c,'site',name='frame_com',pos=vec(-np.array(f['point_for_kin'])),size='.022',rgba='1 .25 .25 1');el(c,'site',name='steering_head',pos=vec(head),size='.018',rgba='.2 1 .5 1')
el(c,'camera',name='side',pos='0 -3.7 .7',xyaxes='1 0 0 0 0 1');el(c,'camera',name='overview',pos='2.4 -3.5 1.8',xyaxes='0.83 0.56 0 -0.22 0.32 0.92')
ET.indent(x);ET.ElementTree(x).write(ROOT/'models/motorcycle.xml',encoding='utf-8',xml_declaration=True)


expected={'mass_kg':sum([f['m_Frame'],f['m_lower_body'],f['m_upper_body'],u['m_upper_fork'],u['m_lower_fork'],s['m_swingarm'],fw['m_FW'],rw['m_RW'],f['m_trim_mass'],2*f['m_pack_bag']]),'front_axle_world_m':(front+[0,0,-f['z0_I_Road'][2]]).tolist(),'rear_axle_world_m':(rear+[0,0,-f['z0_I_Road'][2]]).tolist(),'geometric_wheelbase_m':float(front[0]-rear[0]),'note':'Wheelbase calculated from actual source frames, not top-level nominal wheelbase.'}
if not P.get('rider_enable',True):
   expected['mass_kg'] -= (f['m_lower_body'] + f['m_upper_body'])
(ROOT/'configs/geometry_check.json').write_text(json.dumps(expected,indent=2));print(json.dumps(expected,indent=2))
if args.dynamic:
 dynamic = copy.deepcopy(x)
 dynamic.set('model', 'TUM motorcycle — rigid passive contact test')
 dynamic.find('option').set('integrator', 'implicitfast')
 for b in dynamic.iter('body'):
  for j in list(b.findall('joint')):
   if j.get('name') in {'steer', 'front_susp', 'rear_susp'}:
    b.remove(j)
  if b.get('name') in {'front_wheel', 'rear_wheel'}:
   is_front = b.get('name') == 'front_wheel'
   group, suffix = (fw, 'FW') if is_front else (rw, 'RW')
   el(b, 'geom', name=b.get('name')+'_collision', type='cylinder',
      size=vec([group['r_'+suffix], group['rc_'+suffix]/2]),
      quat=vec([math.sqrt(.5), math.sqrt(.5), 0, 0]),
      contype='1', conaffinity='1', group='3', rgba='0 0 0 0')
 road = dynamic.find(".//geom[@name='road']")
 road.set('contype', '1'); road.set('conaffinity', '1')
 contact = el(dynamic, 'contact')
 for name in ['front_wheel', 'rear_wheel']:
  el(contact, 'pair', geom1='road', geom2=name+'_collision', condim='3',
     friction='1 1 0.005 0.0001 0.0001', solref='0.01 1', solimp='0.9 0.95 0.001')
 ET.indent(dynamic)
 ET.ElementTree(dynamic).write(ROOT/'models/motorcycle_dynamic.xml', encoding='utf-8', xml_declaration=True)
 print('Generated motorcycle_dynamic.xml: free chassis + two wheel hinges; steering and suspension fixed; no actuator.')
 planar = copy.deepcopy(dynamic)
 planar.set('model', 'TUM motorcycle — PLANAR constrained coasting test')
 chassis = planar.find(".//body[@name='chassis']")
 chassis.remove(chassis.find('freejoint'))
 # A mechanical planar restriction for rolling checks, not a balance controller.
 el(chassis, 'joint', name='root_x', type='slide', axis='1 0 0', limited='false')
 el(chassis, 'joint', name='root_z', type='slide', axis='0 0 1', limited='false')
 el(chassis, 'joint', name='root_pitch', type='hinge', axis='0 1 0', limited='false')
 planar.find(".//geom[@name='road']").set('size', '100 10 .1')
 ET.indent(planar)
 ET.ElementTree(planar).write(ROOT/'models/motorcycle_straight.xml', encoding='utf-8', xml_declaration=True)
 print('Generated motorcycle_straight.xml: constrained to x/z/pitch; no lateral motion, roll or yaw.')
 if args.suspension:
  from suspension import build_suspension_models
  build_suspension_models(ROOT, x, dynamic, P)

if args.steering:
 cfg = json.loads((ROOT/'configs/steering.json').read_text())
 steering = ET.parse(ROOT/'models/motorcycle_suspension_free.xml').getroot()
 joint = copy.deepcopy(x.find(".//joint[@name='steer']"))
 joint.set('damping', str(cfg['damping_Nm_s_rad']))
 steering.find(".//body[@name='fork_upper']").insert(0, joint)
 actuator = ET.SubElement(steering, 'actuator')
 ET.SubElement(actuator, 'motor', name='steering_torque', joint='steer', gear='1', ctrllimited='true', ctrlrange=f"{-cfg['maximum_torque_Nm']} {cfg['maximum_torque_Nm']}")
 ET.indent(steering)
 ET.ElementTree(steering).write(ROOT/'models/motorcycle_steering.xml', encoding='utf-8', xml_declaration=True)
 print('Generated motorcycle_steering.xml: free chassis, suspension, passive steering damping and torque input.')

if args.steering:
 from tire_contact import build_rounded
 build_rounded(ROOT)

if args.steering:
 from tire_forces import build_tire_force_model
 build_tire_force_model(ROOT)
