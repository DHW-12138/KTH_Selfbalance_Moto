"""Validate fixed 4 m/s LQR gains across initial roll and speed cases."""
import argparse
import csv
import hashlib
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if not (ROOT / 'balance_env.py').exists():
    ROOT = Path('/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1')
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'rl'))
from balance_env import BalanceEnv
from linear_controller import LinearBalanceController


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=10.)
    parser.add_argument('--long-duration', type=float, default=20.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if min(args.duration, args.long_duration) <= 0:
        parser.error('Durations must be positive.')
    out = args.output or ROOT / 'results/lqr_envelope' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True, exist_ok=False)
    sources = ['rl/linear_controller.py', 'balance_env.py', 'tire_forces.py',
               'configs/motorcycle.json','configs/tire_forces.json',
               'configs/suspension.json','models/motorcycle_tire_forces.xml']
    hashes = {p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in sources}
    config = dict(gains=LinearBalanceController.gains, torque_limit_Nm=10,
                  physics_dt_s=.00005, policy_dt_s=.01,
                  speed_control=False, external_disturbance=False,
                  recovery_definition='Final 1 s continuously: |roll|<0.1 deg and |roll_rate|<0.5 deg/s',
                  arguments={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()},
                  source_hashes=hashes)
    (out/'config.json').write_text(json.dumps(config,indent=2)+'\n')
    cases = [('long',4.,angle,args.long_duration) for angle in (1.,-1.)]
    cases += [('roll',4.,angle,args.duration) for angle in (2.,-2.,3.,-3.,5.,-5.)]
    cases += [('speed',float(speed),angle,args.duration) for speed in range(1,11) if speed!=4 for angle in (1.,-1.)]
    env = BalanceEnv(speed=4.)
    controller = LinearBalanceController()
    results = []
    print('Output:',out,flush=True)
    for index,(kind,speed,roll,duration) in enumerate(cases):
        name = f'{kind}_v{speed:g}_roll{roll:+g}'
        obs = env.reset(speed=speed, roll_rad=np.deg2rad(roll))
        rows = [obs.to_dict() | dict(raw_torque_Nm=0.)]
        saturated = 0
        decisions = 0
        reason = 'time_limit'
        while obs.time_s < duration - 1e-8:
            values = (obs.roll_rad,obs.roll_rate_rad_s,obs.steer_rad,obs.steer_rate_rad_s)
            raw = -sum(k*x for k,x in zip(controller.gains,values))
            torque = controller.torque(obs)
            saturated += int(abs(raw)>10.)
            decisions += 1
            # Check fall conditions at every 1 ms simulator interface period.
            for _ in range(10):
                obs = env.step(torque)
                if abs(obs.roll_rad)>=np.deg2rad(30) or obs.body_ground_contacts:
                    reason = 'fall'
                    break
            rows.append(obs.to_dict() | dict(raw_torque_Nm=raw))
            if reason == 'fall':
                break
        with (out/f'{name}.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        good = [abs(r['roll_rad'])<np.deg2rad(.1) and abs(r['roll_rate_rad_s'])<np.deg2rad(.5) for r in rows]
        last_bad=max((i for i,g in enumerate(good) if not g),default=-1)
        settle=(rows[last_bad+1]['time_s'] if last_bad+1<len(rows) else None)
        recovered=bool(reason=='time_limit' and settle is not None and obs.time_s-settle>=1.)
        result=dict(case=name,kind=kind,initial_speed_m_s=speed,initial_roll_deg=roll,
                    requested_duration_s=duration,duration_s=obs.time_s,reason=reason,recovered=recovered,
                    settling_time_s=settle if recovered else None,
                    final_roll_deg=float(np.degrees(obs.roll_rad)),
                    max_abs_roll_deg=max(abs(np.degrees(r['roll_rad'])) for r in rows),
                    max_abs_steer_deg=max(abs(np.degrees(r['steer_rad'])) for r in rows),
                    max_abs_torque_Nm=max(abs(r['applied_steering_torque_Nm']) for r in rows),
                    saturation_fraction=saturated/max(decisions,1),
                    min_speed_m_s=min(r['forward_speed_m_s'] for r in rows),
                    max_speed_m_s=max(r['forward_speed_m_s'] for r in rows),
                    final_speed_m_s=obs.forward_speed_m_s,
                    max_abs_yaw_deg=max(abs(np.degrees(r['yaw_rad'])) for r in rows))
        results.append(result)
        (out/'summary.json').write_text(json.dumps(results,indent=2)+'\n')
        print(f'{index+1}/{len(cases)} '+json.dumps(result),flush=True)
    for p,digest in hashes.items():
        assert hashlib.sha256((ROOT/p).read_bytes()).hexdigest()==digest,p
    (out/'complete.json').write_text(json.dumps(dict(cases=len(results),source_hashes_unchanged=True),indent=2)+'\n')


if __name__ == '__main__':
    main()
