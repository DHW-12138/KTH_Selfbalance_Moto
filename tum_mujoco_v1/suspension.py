"""TUM spring preload, asymmetric damping and a dynamic rear closed linkage."""
from pathlib import Path
import copy, json, math, xml.etree.ElementTree as ET
import numpy as np
import mujoco

def v(a):return ' '.join(f'{float(x):.10g}' for x in np.asarray(a).ravel())
def add(p,t,**a):return ET.SubElement(p,t,{k:str(x) for k,x in a.items()})
def build_suspension_models(root, static, rigid, parameters):
    cfg=json.loads((root/'configs/suspension.json').read_text())
    groups=parameters['groups'];f=groups['Group_Frame'];s=groups['Group_swingarm'];u=groups['Group_Front_fork']
    model=copy.deepcopy(rigid);model.set('model','TUM suspension: front spring and rear closed linkage')
    model.find('option').set('timestep',str(cfg['timestep_s']))
    model.find('option').set('iterations','100')
    model.find('option').set('tolerance','1e-10')
    for name in ['fork_lower','swingarm']:
        b=model.find(f".//body[@name='{name}']")
        original=static.find(f".//body[@name='{name}']/joint")
        b.append(copy.deepcopy(original))
    chassis=model.find(".//body[@name='chassis']")
    upper=model.find(".//body[@name='fork_upper']")
    lower=model.find(".//body[@name='fork_lower']")
    swing=model.find(".//body[@name='swingarm']")
    # Original front spring lies between fork_joint + local z*L0 and lower joint_fork.
    lj=np.array(lower.get('pos').split(),float)
    add(upper,'site',name='front_shock_top',pos=v(lj+[0,0,u['L0_spring_f']]),size='.009')
    add(lower,'site',name='front_shock_bottom',pos='0 0 0',size='.009')
    add(chassis,'site',name='rear_shock_top',pos=v(f['rear_suspension_top']),size='.009')
    add(swing,'site',name='rear_pull_joint',pos=v(s['p22']),size='.009')
    rocker=add(chassis,'body',name='rear_rocker',pos=v(f['p19']))
    mass=cfg['link_regularization_mass_kg_each']
    add(rocker,'inertial',pos='0 0 0',mass=mass,diaginertia=v([cfg['rocker_inertia_kg_m2']]*3))
    add(rocker,'joint',name='rocker_angle',type='hinge',axis='0 1 0',limited='false')
    add(rocker,'site',name='rear_shock_bottom',pos=v(s['p21']),size='.009')
    for n,point in [('pull_arm',s['p20']),('shock_arm',s['p21'])]:
        add(rocker,'geom',name=n,type='capsule',fromto=v([0,0,0,*point]),size='.01',rgba='.9 .55 .1 1')
    angle=cfg['pull_rod_initial_y_rad'];length=cfg['pull_rod_length_m']
    rod=add(rocker,'body',name='rear_pull_rod',pos=v(s['p20']),quat=v([math.cos(angle/2),0,math.sin(angle/2),0]))
    add(rod,'inertial',pos=v([-length/2,0,0]),mass=mass,diaginertia=v([cfg['pull_rod_inertia_kg_m2']]*3))
    add(rod,'joint',name='pull_rod_angle',type='hinge',axis='0 1 0',limited='false')
    add(rod,'site',name='pull_rod_end',pos=v([-length,0,0]),size='.009')
    add(rod,'geom',name='pull_rod_visual',type='capsule',fromto=v([0,0,0,-length,0,0]),size='.008',rgba='.15 .8 .8 1')
    eq=add(model,'equality')
    add(eq,'connect',name='rear_link_closure',site1='pull_rod_end',site2='rear_pull_joint',solref=v([cfg['closure_timeconst_s'],1]),solimp='.9999 .9999 .001')
    tendons=add(model,'tendon')
    for name,k,L0,preload in [('front',u['c_suspension_f'],u['L0_spring_f'],cfg['front_preload_N']),('rear',s['c_suspension_r'],s['L0_spring_r'],cfg['rear_preload_N'])]:
        baseline=u['Fd_compression_f']/2 if name=='front' else s['Fd_compression_r']
        spring=add(tendons,'spatial',name=name+'_shock',stiffness=k,springlength=L0+preload/k,damping=baseline,width='.012',rgba='.3 1 .4 1')
        add(spring,'site',site=name+'_shock_top');add(spring,'site',site=name+'_shock_bottom')
    planar=copy.deepcopy(model);planar.set('model','TUM suspension coasting — PLANAR constrained')
    c=planar.find(".//body[@name='chassis']");c.remove(c.find('freejoint'))
    for name,kind,axis in [('root_x','slide','1 0 0'),('root_z','slide','0 0 1'),('root_pitch','hinge','0 1 0')]:add(c,'joint',name=name,type=kind,axis=axis,limited='false')
    for name,tree in [('motorcycle_suspension_free.xml',model),('motorcycle_suspension.xml',planar)]:
        tree.find(".//geom[@name='road']").set('size','100 10 .1')
        ET.indent(tree);ET.ElementTree(tree).write(root/'models'/name,encoding='utf-8',xml_declaration=True)
    print('Generated suspension models: front slide + rear swingarm/rocker/pull rod closed loop, preloaded spatial springs.')

class Suspension:
    def __init__(self,model,root=None):
        self.model=model;root=Path(root or Path(__file__).resolve().parent)
        p=json.loads((root/'configs/motorcycle.json').read_text())['groups']
        self.cfg=json.loads((root/'configs/suspension.json').read_text())
        u=p['Group_Front_fork'];s=p['Group_swingarm']
        self.coefficients={'front_shock':(u['Fd_compression_f']/2,u['Fd_rebound_f']/2),'rear_shock':(s['Fd_compression_r'],s['Fd_rebound_r'])}
        self.damping_entries=[(model.tendon(name).id,compression,rebound) for name,(compression,rebound) in self.coefficients.items()]
        self.nominal={'front_shock':u['L0_spring_f'],'rear_shock':s['L0_spring_r']}
    def update(self,data):
        # Compute length velocities, select a branch, then let implicitfast treat damping implicitly.
        mujoco.mj_forward(self.model,data)
        for i,compression,rebound in self.damping_entries:
            self.model.tendon_damping[i]=compression if data.ten_velocity[i]<0 else rebound
    def step(self,data):
        self.update(data);mujoco.mj_step(self.model,data)
    def observe(self,data):
        result={}
        for name in self.coefficients:
            i=self.model.tendon(name).id;speed=float(data.ten_velocity[i]);length=float(data.ten_length[i])
            result[name+'_length_m']=length
            result[name+'_compression_m']=self.nominal[name]-length
            result[name+'_velocity_m_s']=speed
            result[name+'_spring_N']=float(self.model.tendon_stiffness[i]*(self.model.tendon_lengthspring[i,0]-length))
            result[name+'_damping_N']=float(-self.model.tendon_damping[i]*speed)
        a=data.site_xpos[self.model.site('pull_rod_end').id];b=data.site_xpos[self.model.site('rear_pull_joint').id]
        result['closure_error_m']=float(np.linalg.norm(a-b))
        for name in ['front_susp','rear_susp','rocker_angle','pull_rod_angle']:
            j=self.model.joint(name);result[name]=float(data.qpos[j.qposadr[0]])
        return result
