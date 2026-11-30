"""Replay saved 4m/s trials and audit >90deg roll against orientation/contact."""
import sys,csv,json,math
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from balance_env import BalanceEnv
from crash_contact import crash_state
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results/roll_after_fall';OUT.mkdir(parents=True,exist_ok=True)
def snapshot(env,obs):
    R=env.data.xmat[env.chassis].reshape(3,3)
    contacts,penetration=crash_state(env.model,env.data)
    return {'time_s':obs.time_s,'roll_deg':math.degrees(obs.roll_rad),
            'matrix_roll_deg':math.degrees(math.atan2(R[2,1],R[2,2])),
            'pitch_deg':math.degrees(math.asin(float(np.clip(-R[2,0],-1,1)))),
            'chassis_up_tilt_deg':math.degrees(math.acos(float(np.clip(R[2,2],-1,1)))),
            'chassis_z_m':float(env.data.xpos[env.chassis,2]),'body_ground_contacts':contacts,
            'crash_penetration_m':penetration,'warnings':int(env.data.warning.number.sum())}
def main():
    env=BalanceEnv(speed=4);results=[]
    for name in ['zero','pid']:
        source=ROOT/f'results/pid_visual_4mps/{name}.csv';rows=list(csv.DictReader(source.open()));obs=env.reset(4)
        records=[snapshot(env,obs)];error=0.
        for row in rows[1:]:
            axis=env.data.xmat[env.chassis].reshape(3,3)[:,0]
            env.set_disturbance(torque_world_Nm=float(row['roll_disturbance_Nm'])*axis)
            obs=env.step(float(row['steering_command']));record=snapshot(env,obs);records.append(record)
            error=max(error,abs(obs.roll_rad-float(row['roll_rad'])))
        peak=max(records,key=lambda r:abs(r['roll_deg']));first=next((r for r in records if r['body_ground_contacts']),None)
        result={'case':name,'peak':peak,'first_body_contact':first,'final':records[-1],
                'max_replay_roll_error_rad':error,
                'max_quaternion_matrix_roll_error_deg':max(abs(r['roll_deg']-r['matrix_roll_deg']) for r in records),
                'max_crash_penetration_m':max(r['crash_penetration_m'] for r in records),
                'max_abs_pitch_deg':max(abs(r['pitch_deg']) for r in records),
                'max_sample_roll_change_deg':max(abs(b['roll_deg']-a['roll_deg']) for a,b in zip(records,records[1:])),
                'max_warnings':max(r['warnings'] for r in records)}
        assert error<1e-8 and result['max_quaternion_matrix_roll_error_deg']<1e-8
        with (OUT/f'{name}.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(records[0]));writer.writeheader();writer.writerows(records)
        results.append(result);print(json.dumps(result),flush=True)
    (OUT/'check.json').write_text(json.dumps(results,indent=2))
if __name__=='__main__':main()
