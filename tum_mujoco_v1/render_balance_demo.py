"""Render the 4 m/s PID disturbance test as a standalone GIF (EGL)."""
import math
from pathlib import Path
import mujoco
from PIL import Image,ImageDraw,ImageFont
from balance_env import BalanceEnv
from roll_pid_controller import RollPID


def main():
    env=BalanceEnv(speed=4);pid=RollPID();obs=env.observe()
    renderer=mujoco.Renderer(env.model,height=400,width=640)
    camera=mujoco.MjvCamera();camera.distance=3.;camera.azimuth=135;camera.elevation=-15
    frames=[]
    try:font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',16)
    except OSError:font=ImageFont.load_default()
    next_frame=0.
    for i in range(10000):
        phase=(obs.time_s-1)/.2
        pulse=10*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0.
        env.set_disturbance(torque_world_Nm=pulse*env.data.xmat[env.chassis].reshape(3,3)[:,0])
        obs=env.step(pid.update(obs))
        if obs.time_s+1e-9>=next_frame:
            camera.lookat[:]=env.data.xpos[env.chassis]
            renderer.update_scene(env.data,camera=camera)
            frame=Image.fromarray(renderer.render().copy())
            draw=ImageDraw.Draw(frame);draw.rectangle((0,0,640,80),fill=(20,23,28))
            lines=[f'PID | initial speed 4 m/s | t = {obs.time_s:.2f} s',
                   f'Roll {math.degrees(obs.roll_rad):+.2f} deg | Steering torque {obs.applied_steering_torque_Nm:+.2f} Nm',
                   'BODY GROUND CONTACT' if obs.body_ground_contacts else f'External roll disturbance {pulse:.1f} Nm']
            for j,line in enumerate(lines):draw.text((10,5+j*24),line,font=font,fill=(255,105,90) if j==2 and obs.body_ground_contacts else (240,240,240))
            frames.append(frame);next_frame+=.1
    renderer.close()
    out=Path(__file__).resolve().parent/'results/pid_visual_4mps/pid_4mps.gif'
    out.parent.mkdir(parents=True,exist_ok=True)
    frames[min(35,len(frames)-1)].save(out.with_name('pid_4mps_preview.png'))
    frames[0].save(out,save_all=True,append_images=frames[1:],duration=100,loop=0,optimize=False)
    print('Saved',out,flush=True)


if __name__=='__main__':main()
