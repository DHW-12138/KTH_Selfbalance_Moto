"""Small-slip tire forces, source load-dependent stiffness, contact-point application."""
from pathlib import Path
import json,math,xml.etree.ElementTree as ET
import mujoco,numpy as np
from suspension import Suspension
from source_tire import source_forces,lateral as source_lateral
from crash_contact import add_crash_contacts
from tire_effects import lateral_stiffness,relaxation_length,relax_angle,equivalent_effects
ROOT=Path(__file__).resolve().parent

def build_tire_force_model(root=ROOT):
    tree=ET.parse(root/'models/motorcycle_steering_rounded.xml');model=tree.getroot()
    model.set('model','TUM simplified tire forces: native normal contact only')
    groups=json.loads((root/'configs/motorcycle.json').read_text())['groups']
    for wheel,group,suffix in [('front_wheel','Group_Front_wheel','FW'),('rear_wheel','Group_Rear_wheel','RW')]:
        geom=model.find(f".//geom[@name='{wheel}_collision']")
        geom.set('type','ellipsoid');geom.attrib.pop('mesh',None)
        geom.set('size',f"{groups[group]['r_'+suffix]} {groups[group]['rc_'+suffix]} {groups[group]['r_'+suffix]}")
    for pair in model.findall('./contact/pair'):
        pair.set('condim','1');pair.set('friction','0 0 0 0 0')
    add_crash_contacts(model)
    ET.indent(model);tree.write(root/'models/motorcycle_tire_forces.xml',encoding='utf-8',xml_declaration=True)

def stiffness(group,normal,suffix):
    nominal=group['Fz0_'+suffix];dfz=(normal-nominal)/nominal
    ky=group['pKy1']*nominal*math.sin(group['pKy2']*math.atan(normal/(group['pKy3']*nominal)))
    kx=normal*(group['pKx1']+group['pKx2']*dfz)*math.exp(group['pKx3']*dfz)
    return max(0.,ky),max(0.,kx)

def force_law(group,normal,vx,slip_x,slip_y,suffix,cfg):
    den=math.hypot(vx,cfg['speed_regularization_m_s'])
    alpha=math.atan2(slip_y,den);kappa=-slip_x/den
    ky,kx=stiffness(group,normal,suffix)
    fx=kx*kappa;fy=-ky*alpha;limit=cfg['friction_coefficient']*normal
    scale=min(1.,limit/max(math.hypot(fx,fy),1e-12))
    return fx*scale,fy*scale,alpha,kappa,ky,kx

class TireDynamics:
    def __init__(self,model,root=ROOT,update_steps=None,equivalent_deformation=None):
        self.model=model;self.suspension=Suspension(model,root)
        self.cfg=json.loads((root/'configs/tire_forces.json').read_text())
        if self.cfg['friction_coefficient']<0 or self.cfg['speed_regularization_m_s']<=0 or self.cfg['minimum_normal_load_N']<0 or not all(math.isfinite(self.cfg[k]) for k in ['friction_coefficient','speed_regularization_m_s','minimum_normal_load_N']):raise ValueError('Invalid tire force configuration.')
        self.source_model=self.cfg.get('constitutive_model','equivalent')=='tum_source'
        self.deformation=self.cfg.get('equivalent_deformation',False) if equivalent_deformation is None else equivalent_deformation
        if self.deformation and (self.cfg['minimum_relaxation_length_m']<=0 or not math.isfinite(self.cfg['minimum_relaxation_length_m']) or any(len(c)!=3 or not all(math.isfinite(v) for v in c) for c in self.cfg['relaxation_coefficients'].values())):raise ValueError('Invalid relaxation configuration.')
        self.groups=json.loads((root/'configs/motorcycle.json').read_text())['groups']
        if not np.all(model.pair_dim==1):raise ValueError('Tire forces require native frictionless normal-only wheel contact.')
        self.wheels=[('front','front_wheel','Group_Front_wheel','FW'),('rear','rear_wheel','Group_Rear_wheel','RW')]
        self.update_steps=int(self.cfg.get('update_steps',2) if update_steps is None else update_steps)
        if self.update_steps<1:raise ValueError('update_steps must be positive.')
        self.metadata=[(prefix,model.geom(wheel+'_collision').id,model.body(wheel).id,self.groups[group],suffix) for prefix,wheel,group,suffix in self.wheels]
        self.contact_force=np.zeros(6);self.zero_torque=np.zeros(3)
        self.J=np.zeros((3,model.nv));self.Jr=np.zeros((3,model.nv));self.latest={};self.reset()
    def reset(self):
        self.remaining=0;self.last_time=-1.;self.last_refresh=None
        self.alpha_state={'front':0.,'rear':0.}
        self.held_force=np.zeros(self.model.nv)
        self.latest={}
        for prefix,_,_,_ in self.wheels:
            for key in ['normal_N','alpha_rad','kappa','Fx_N','Fy_N','cornering_stiffness_N_rad','contact_power_W','camber_rad','alpha_relaxed_rad','camber_Fy_N','slip_Fy_N','pneumatic_trail_m','aligning_Mz_Nm','relaxation_length_m']:
                self.latest[prefix+'_tire_'+key]=0.
    def step(self,data):
        m=self.model
        if data.time<self.last_time:self.reset()
        self.last_time=float(data.time)
        if self.remaining>0:
            data.qfrc_applied[:]=self.held_force
            self.suspension.update(data)
            active_geoms={g for i in range(data.ncon) if data.contact[i].efc_address>=0 for g in (data.contact[i].geom1,data.contact[i].geom2)}
            lost_contact=any(self.latest[prefix+'_tire_normal_N']>=self.cfg['minimum_normal_load_N'] and gid not in active_geoms for prefix,gid,_,_,_ in self.metadata)
            if not lost_contact:
                mujoco.mj_step(m,data)
                self.remaining-=1
                return
            self.remaining=0
        # This runner owns applied generalized forces. First solve current normal
        # loads without tangential forces, then evaluate and apply explicit tires.
        data.qfrc_applied[:]=0
        self.suspension.update(data)
        for key in self.latest:self.latest[key]=0.
        elapsed=self.model.opt.timestep if self.last_refresh is None else max(0.,float(data.time)-self.last_refresh)
        self.last_refresh=float(data.time)
        low_speed=False
        for prefix,gid,bid,g,suffix in self.metadata:
            normal=0.;up=np.zeros(3)
            for i in range(data.ncon):
                c=data.contact[i]
                if gid not in [c.geom1,c.geom2] or c.efc_address<0:continue
                f=self.contact_force;mujoco.mj_contactForce(m,data,i,f)
                if f[0]>0:
                    normal+=float(f[0]);up+=f[0]*c.frame[:3]*(1 if c.geom2==gid else -1)
            self.latest[prefix+'_tire_normal_N']=normal
            if normal<self.cfg['minimum_normal_load_N']:
                self.alpha_state[prefix]=0.
                continue
            up/=math.sqrt(float(up@up))
            axis=data.xmat[bid].reshape(3,3)[:,1]
            lateral=axis-up*(axis@up);length=math.sqrt(float(lateral@lateral))
            if length<1e-6:continue
            lateral/=length;forward=np.array([lateral[1]*up[2]-lateral[2]*up[1], lateral[2]*up[0]-lateral[0]*up[2], lateral[0]*up[1]-lateral[1]*up[0]])
            # Use the analytic ellipsoid support point, matching native normal
            # contact, to avoid polygonal tread ripple in tangential slip.
            axis=axis/math.sqrt(float(axis@axis))
            projection=float(axis@up);radial=up-axis*projection
            radius=g['r_'+suffix];width=g['rc_'+suffix]
            support=(radius*radius*radial+width*width*projection*axis)/math.sqrt(radius*radius*(radial@radial)+width*width*projection*projection)
            point=data.xpos[bid]-support
            mujoco.mj_jac(m,data,self.J,self.Jr,point,bid);contact_velocity=self.J@data.qvel
            slip_x=float(contact_velocity@forward);slip_y=float(contact_velocity@lateral)
            mujoco.mj_jac(m,data,self.J,self.Jr,data.xpos[bid],bid);vx=float((self.J@data.qvel)@forward)
            fx,fy,alpha,kappa,ky,_=force_law(g,normal,vx,slip_x,slip_y,suffix,self.cfg)
            gamma=math.asin(max(-1.,min(1.,projection)))
            mz=0.;camber=0.;trail=0.;length=0.;effective_alpha=alpha;fy_slip=fy
            if self.deformation:
                ky=lateral_stiffness(g,normal,suffix,gamma)
                length=relaxation_length(ky,vx,suffix,self.cfg)
                self.alpha_state[prefix]=relax_angle(self.alpha_state[prefix],alpha,vx,length,elapsed)
                weight=abs(vx)/math.hypot(vx,self.cfg['speed_regularization_m_s'])
                effective_alpha=weight*self.alpha_state[prefix]+(1-weight)*alpha
                if self.source_model:
                    fx,fy,mz,trail=source_forces(g,normal,suffix,gamma,effective_alpha,kappa)
                    # Keep source constitutive values above, then apply explicit
                    # low-speed and reverse-travel extensions in the adapter.
                    fy_slip=source_lateral(g,normal,suffix,0.,effective_alpha,kappa)
                    camber=fy-fy_slip
                    fy=fy_slip+weight*camber;camber*=weight
                    mz*=weight*(1 if vx>=0 else -1);trail*=weight
                else:
                    camber,trail,residual=equivalent_effects(g,normal,suffix,gamma,effective_alpha,kappa,vx,self.cfg)
                    _,kx=stiffness(g,normal,suffix)
                    fx=kx*kappa;fy_slip=-ky*effective_alpha;fy=fy_slip+camber
                    mz=-trail*fy_slip*(1 if vx>=0 else -1)+residual
                scale=min(1.,self.cfg['friction_coefficient']*normal/max(math.hypot(fx,fy),1e-12))
                fx*=scale;fy*=scale;fy_slip*=scale;camber*=scale;mz*=scale
            low_speed=low_speed or abs(vx)<1.
            force=fx*forward+fy*lateral
            # Reuse the contact Jacobian for generalized force projection.
            mujoco.mj_jac(m,data,self.J,self.Jr,point,bid)
            data.qfrc_applied[:]+=self.J.T@force+self.Jr.T@(mz*up)
            for key,value in [('alpha_rad',alpha),('kappa',kappa),('Fx_N',fx),('Fy_N',fy),('cornering_stiffness_N_rad',ky),('contact_power_W',float(force@contact_velocity)),('camber_rad',gamma),('alpha_relaxed_rad',effective_alpha),('camber_Fy_N',camber),('slip_Fy_N',fy_slip),('pneumatic_trail_m',trail),('aligning_Mz_Nm',mz),('relaxation_length_m',length)]:
                self.latest[prefix+'_tire_'+key]=float(value)
        self.held_force[:]=data.qfrc_applied
        self.remaining=0 if low_speed else self.update_steps-1
        mujoco.mj_step(m,data)
    def observe(self,data):return self.suspension.observe(data)|self.latest
if __name__=='__main__':build_tire_force_model()
