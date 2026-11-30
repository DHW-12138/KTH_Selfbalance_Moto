"""MuJoCo-only process: JSON pipes, optional viewer, no ROS imports."""
import json,math,sys,threading,queue,time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from balance_env import BalanceEnv
from run_balance import ViewerKeys


def send(value):
    print(json.dumps(value,allow_nan=False),flush=True)


def main():
    config=json.loads(sys.stdin.readline())
    env=BalanceEnv(speed=config['speed'],control_dt=config['control_dt'],torque_limit_Nm=config['torque_limit'])
    keys=ViewerKeys();viewer=None
    if config.get('viewer',False):
        import mujoco.viewer
        viewer=mujoco.viewer.launch_passive(env.model,env.data,key_callback=keys)
        with viewer.lock():
            viewer.cam.distance=3.;viewer.cam.azimuth=135;viewer.cam.elevation=-15
    inputs=queue.Queue()
    def read():
        try:
            for line in sys.stdin:inputs.put(json.loads(line))
        except Exception as exc:inputs.put({'read_error':str(exc)})
        inputs.put(None)
    threading.Thread(target=read,daemon=True).start()
    send({'observation':env.observe().to_dict()});last_render=0.
    try:
        while True:
            if viewer is not None:
                if not viewer.is_running():send({'event':'close'});return
                for action in keys.drain():send({'event':action})
                if time.monotonic()-last_render>=1/60:
                    with viewer.lock():viewer.cam.lookat[:]=env.data.xpos[env.chassis]+[0,0,.15]
                    viewer.sync();last_render=time.monotonic()
            try:action=inputs.get(timeout=.001)
            except queue.Empty:continue
            if action is None:return
            try:
                if 'read_error' in action:raise ValueError(action['read_error'])
                if action['mode']=='reset':obs=env.reset(config['speed'])
                else:
                    phase=(env.data.time-config.get('pulse_start_s',.5))/config.get('pulse_duration_s',.2)
                    pulse=.5*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0.
                    env.set_disturbance(torque_world_Nm=config.get('roll_pulse_Nm',0.)*pulse*env.data.xmat[env.chassis].reshape(3,3)[:,0])
                    if action['mode']=='torque':obs=env.step(action['value'])
                    elif action['mode']=='angle':obs=env.step_angle(action['value'],kp_Nm_rad=config['angle_kp'],kd_Nm_s_rad=config['angle_kd'])
                    else:raise ValueError('Unknown input mode.')
                send({'observation':obs.to_dict()})
            except Exception as exc:send({'error':str(exc)});return
    finally:
        if viewer is not None:viewer.close()


if __name__=='__main__':main()
