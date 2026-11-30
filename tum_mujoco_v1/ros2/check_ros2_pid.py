"""Actual ROS PID integration plus deterministic offline command replay."""
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from roll_pid_controller import RollPID
OUT=ROOT/'results/ros2_pid'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    env=dict(os.environ,ROS_DOMAIN_ID='74',ROS_LOG_DIR=str(OUT/'ros_logs'))
    results=[]
    for name,controller in [('pid','roll_pid_controller:control'),('zero','ros2_example_controller:control')]:
        processes=[];logs=[]
        output=OUT/f'{name}.csv'
        try:
            log=(OUT/f'{name}_controller.log').open('w');logs.append(log)
            processes.append(subprocess.Popen([sys.executable,str(ROOT/'ros2/run_controller.py'),
                '--ros-args','-p',f'controller:={controller}'],env=env,stdout=log,stderr=subprocess.STDOUT))
            log=(OUT/f'{name}_sim.log').open('w');logs.append(log)
            sim=subprocess.Popen([sys.executable,str(ROOT/'ros2/run_sim.py'),'--ros-args',
                '-p','duration:=2.0','-p','speed:=8.0','-p','roll_pulse_Nm:=20.0',
                '-p',f'output:={output}'],env=env,stdout=log,stderr=subprocess.STDOUT)
            processes.append(sim)
            code=sim.wait(timeout=90)
            assert code==0, f'{name} failed; see {log.name}'
            summary=json.loads(output.with_suffix('.summary.json').read_text())
            rows=list(csv.DictReader(output.open()))
            assert summary['steps']==2000 and summary['failure'] is None
            assert [int(r['seq']) for r in rows]==list(range(2001))
            errors=[];pid=RollPID()
            for previous,current in zip(rows,rows[1:]):
                assert abs(float(current['time_s'])-float(previous['time_s'])-.001)<1e-9
                assert abs(float(current['steering_command']))<=10
                assert abs(float(current['steering_command'])-float(current['applied_steering_torque_Nm']))<1e-9
                obs=SimpleNamespace(time_s=float(previous['time_s']),roll_rad=float(previous['roll_rad']),
                                    roll_rate_rad_s=float(previous['roll_rate_rad_s']),input_mode='torque')
                expected=pid.update(obs) if name=='pid' else 0.
                errors.append(abs(expected-float(current['steering_command'])))
            assert max(errors)<1e-9
            peak=max(abs(float(r['steering_command'])) for r in rows)
            if name=='pid':assert peak>.01
            else:assert peak==0
            result={'case':name,'passed':True,'steps':summary['steps'],'duration_s':summary['simulation_time_s'],
                    'max_abs_torque_Nm':peak,'max_abs_roll_deg':max(abs(math.degrees(float(r['roll_rad']))) for r in rows),
                    'final_roll_deg':math.degrees(float(rows[-1]['roll_rad'])),
                    'max_command_replay_error_Nm':max(errors),'body_ground_contact':any(int(r['body_ground_contacts']) for r in rows)}
            results.append(result);print(json.dumps(result),flush=True)
        finally:
            for proc in processes:
                if proc.poll() is None:
                    proc.terminate()
                    try:proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait()
            for log in logs:log.close()
    (OUT/'check.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':main()
