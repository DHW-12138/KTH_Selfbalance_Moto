"""Integration checks for direct stdin controls and real ROS pause/reset services."""
import csv,json,os,subprocess,time,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'results/run_controls';OUT.mkdir(parents=True,exist_ok=True)
def rows(path):
    try:return list(csv.DictReader(path.open()))
    except FileNotFoundError:return []
def wait(predicate,timeout=30):
    start=time.monotonic()
    while time.monotonic()-start<timeout:
        if predicate():return
        time.sleep(.02)
    raise TimeoutError('Condition not reached')
def identical_restart(data):
    first={r['time_s']:r for r in data if r['trial_id']=='0'}
    matched=0
    for r in data:
        if r['trial_id']=='1' and r['time_s'] in first:
            for key in ['roll_rad','steer_rad','applied_steering_torque_Nm']:
                assert abs(float(r[key])-float(first[r['time_s']][key]))<1e-10
            matched+=1
    assert matched>1
    return matched

def direct():
    out=OUT/'direct.csv';out.unlink(missing_ok=True)
    with (OUT/'direct.log').open('w') as log:
        p=subprocess.Popen([str(ROOT/'.venv/bin/python'),'-u',str(ROOT/'run_balance.py'),'--headless','--stdin-controls','--hold','--duration','2','--controller','roll_pid_controller:control','--output',str(out)],stdin=subprocess.PIPE,stdout=log,stderr=log,text=True)
        def send(action):p.stdin.write(json.dumps({'action':action})+'\n');p.stdin.flush()
        try:
            wait(lambda:len(rows(out))>100)
            send('pause');time.sleep(.3);a=rows(out);time.sleep(.2);b=rows(out);assert a==b
            send('reset');wait(lambda:any(r['trial_id']=='1' for r in rows(out)))
            send('pause');time.sleep(.3);r=rows(out);assert any(x['trial_id']=='1' and float(x['time_s'])==0 for x in r)
            send('resume');wait(lambda:len(rows(out))>len(r));send('stop');assert p.wait(timeout=5)==0
            return {'pause_freezes':True,'reset_trial_time_zero':True,'resume_advances':True,'matching_restart_samples':identical_restart(rows(out))}
        finally:
            if p.poll() is None:p.terminate();p.wait()
def ros():
    import rclpy
    from std_srvs.srv import SetBool,Trigger
    os.environ['ROS_DOMAIN_ID']='76';os.environ['ROS_LOG_DIR']=str(OUT/'ros_logs')
    out=OUT/'ros.csv';out.unlink(missing_ok=True);logs=[];processes=[]
    rclpy.init();node=rclpy.create_node('check_controls')
    pause=node.create_client(SetBool,'/balance/pause');reset=node.create_client(Trigger,'/balance/reset')
    def call(client,req):
        assert client.wait_for_service(timeout_sec=20)
        f=client.call_async(req);rclpy.spin_until_future_complete(node,f,timeout_sec=10);assert f.done() and f.result().success
    try:
        for name,cmd in [('controller',[sys.executable,str(ROOT/'ros2/run_controller.py'),'--ros-args','-p','controller:=roll_pid_controller:control']),('sim',[sys.executable,str(ROOT/'ros2/run_sim.py'),'--ros-args','-p','duration:=2.0','-p','hold:=true','-p',f'output:={out}'])]:
            log=(OUT/f'{name}.log').open('w');logs.append(log);processes.append(subprocess.Popen(cmd,stdout=log,stderr=log))
        wait(lambda:len(rows(out))>100)
        call(pause,SetBool.Request(data=True));time.sleep(.2);a=rows(out);time.sleep(.2);assert a==rows(out)
        call(reset,Trigger.Request());wait(lambda:any(r['trial_id']=='1' for r in rows(out)))
        call(pause,SetBool.Request(data=True));time.sleep(.2);r=rows(out);assert any(x['trial_id']=='1' and float(x['time_s'])==0 for x in r)
        call(pause,SetBool.Request(data=False));wait(lambda:len(rows(out))>len(r))
        assert all(p.poll() is None for p in processes)
        return {'pause_freezes':True,'reset_new_trial':True,'pid_reset_handshake':True,'resume_advances':True,'matching_restart_samples':identical_restart(rows(out))}
    finally:
        for p in processes:
            if p.poll() is None:p.terminate();p.wait(timeout=5)
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
if __name__=='__main__':
    result={'direct':direct(),'ros2':ros()};(OUT/'check.json').write_text(json.dumps(result,indent=2));print(result)
