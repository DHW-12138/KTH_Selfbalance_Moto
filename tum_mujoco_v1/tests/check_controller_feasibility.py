import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
"""State/API consistency and a longer fixed-step PID/reference trial."""
import csv,json,math
from pathlib import Path
from types import SimpleNamespace
import mujoco,numpy as np
from balance_env import BalanceEnv
from roll_pid_controller import RollPID

OUT=Path(__file__).resolve().parents[1]/'results/controller_feasibility'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    env=BalanceEnv(speed=8)
    m,d=env.model,env.data
    initial=d.qpos.copy()
    errors=[]
    # Check observation rates using kinematics alone, with nonzero roll/pitch/yaw.
    for angles in [(.1,.08,.2),(-.15,-.1,-.3),(.02,0.,0.)]:
        roll,pitch,yaw=angles
        cr,sr=math.cos(roll/2),math.sin(roll/2)
        cp,sp=math.cos(pitch/2),math.sin(pitch/2)
        cy,sy=math.cos(yaw/2),math.sin(yaw/2)
        d.qpos[:]=initial
        d.qpos[3:7]=[cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy]
        d.qvel[:]=0.;d.qvel[:6]=[3.,.2,-.1,.11,-.07,.09]
        a=env.observe();before=d.qpos.copy()
        mujoco.mj_integratePos(m,d.qpos,d.qvel,1e-7)
        b=env.observe()
        errors.append({'roll_rate_error_rad_s':abs((b.roll_rad-a.roll_rad)/1e-7-a.roll_rate_rad_s),
                       'yaw_rate_error_rad_s':abs((b.yaw_rad-a.yaw_rad)/1e-7-a.yaw_rate_rad_s)})
        d.qpos[:]=before
    assert max(max(r.values()) for r in errors)<1e-5,errors
    results=[]
    for name in ['zero','pid']:
        obs=env.reset(8);pid=RollPID();peak_gap=0.;peakload=0.;saturation=0;rolls=[]
        with (OUT/f'{name}.csv').open('w',newline='') as f:
            columns=list(obs.to_dict())+['roll_disturbance_Nm','closure_error_m']
            writer=csv.DictWriter(f,fieldnames=columns);writer.writeheader()
            for i in range(10000):
                phase=(d.time-.5)/.2
                pulse=20*.5*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0.
                env.set_disturbance(torque_world_Nm=pulse*d.xmat[env.chassis].reshape(3,3)[:,0])
                command=pid.update(obs) if name=='pid' else 0.
                obs=env.step(command)
                diagnostics=env.tires.observe(d)
                gap=diagnostics['closure_error_m'];peak_gap=max(peak_gap,gap)
                peakload=max(peakload,diagnostics['front_tire_normal_N'],diagnostics['rear_tire_normal_N'])
                saturation+=int(abs(command)>=9.999)
                rolls.append(abs(math.degrees(obs.roll_rad)))
                if i%10==0:writer.writerow({**obs.to_dict(),'roll_disturbance_Nm':pulse,'closure_error_m':gap})
        result={'case':name,'speed_m_s':8,'duration_s':obs.time_s,'steps':10000,
                'max_roll_deg':max(rolls),'tail_2s_max_roll_deg':max(rolls[-2000:]),
                'final_roll_deg':math.degrees(obs.roll_rad),'saturated_fraction':saturation/10000,
                'max_closure_error_m':peak_gap,'max_normal_load_N':peakload,
                'warnings':d.warning.number.tolist(),'final_body_contacts':obs.body_ground_contacts}
        results.append(result);print(json.dumps(result),flush=True)
    (OUT/'check.json').write_text(json.dumps({'rate_checks':errors,'trials':results},indent=2))


if __name__=='__main__':main()
