"""Real ROS two-process integration test; no balance claim."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'results/ros2_bridge'
OUT.mkdir(parents=True,exist_ok=True)


def main():
    env=dict(os.environ,ROS_DOMAIN_ID='73',ROS_LOG_DIR=str(OUT/'ros_logs'))
    results=[]
    controller_file=OUT/'test_controller.py'
    controller_file.write_text('def control(obs):\n    return 2.0 if .01 <= obs.time_s < .03 else 0.0\n')
    env['PYTHONPATH']=str(OUT)+os.pathsep+env.get('PYTHONPATH','')
    for mode in ['torque','angle','timeout']:
        output=OUT/f'integration_{mode}.csv'
        processes=[]
        logs=[]
        try:
            if mode!='timeout':
                logfile=(OUT/f'{mode}_controller.log').open('w');logs.append(logfile)
                processes.append(subprocess.Popen([sys.executable,str(ROOT/'ros2/run_controller.py'),
                    '--ros-args','-p',f'controller:={"test_controller:control" if mode=="torque" else "ros2_example_controller:control"}'],env=env,stdout=logfile,stderr=subprocess.STDOUT))
            logfile=(OUT/f'{mode}_sim.log').open('w');logs.append(logfile)
            command=[sys.executable,str(ROOT/'ros2/run_sim.py'),'--ros-args','-p',
                f'input_mode:={mode if mode!="timeout" else "torque"}','-p','duration:=0.05',
                '-p',f'output:={output}']
            if mode=='timeout':command+=['-p','command_timeout:=0.3']
            sim=subprocess.Popen(command,env=env,stdout=logfile,stderr=subprocess.STDOUT);processes.append(sim)
            code=sim.wait(timeout=40)
            for file in logs:file.flush()
            summary=json.loads(output.with_suffix('.summary.json').read_text())
            rows=list(csv.DictReader(output.open()))
            if mode=='timeout':
                assert code==1 and summary['steps']==0 and summary['failure']
            else:
                assert code==0 and summary['steps']==50 and summary['failure'] is None
                assert abs(summary['simulation_time_s']-.05)<1e-9
                assert [int(r['seq']) for r in rows]==list(range(51))
                if mode=='torque':assert max(float(r['applied_steering_torque_Nm']) for r in rows)==2.
            results.append({'case':mode,'passed':True,**summary})
            print(json.dumps(results[-1]),flush=True)
        finally:
            for process in processes:
                if process.poll() is None:
                    process.terminate()
                    try:process.wait(timeout=5)
                    except subprocess.TimeoutExpired:process.kill();process.wait()
            for file in logs:file.close()
    (OUT/'integration_check.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':main()
