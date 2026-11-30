"""Render side-by-side 3D videos of LQI scenarios (offscreen, MP4 via ffmpeg).

Example:
  MUJOCO_GL=egl .venv/bin/python -m lqi.render --speed 4 --roll 3 \
      --controllers lqi_tuned zero --output results/lqi_videos/v4_roll3.mp4
Use MUJOCO_GL=osmesa where no GPU/EGL is available.
"""
import argparse
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from balance_env import BalanceEnv
from lqi.simulate import FALL_ROLL_RAD, scenario
from lqi.validate import controller_configs, make_controller, _CONFIGS

ROOT = Path(__file__).resolve().parents[1]
NAMES = {'lqi_tuned': 'LQI tuned', 'lqi_untuned': 'LQI untuned (paper model)',
         'lqr_existing': 'Existing LQR', 'zero': 'Zero steering'}


def frames_for(name, case, width, height, fps, phi_ref_schedule=None):
    env = BalanceEnv(speed=case['speed'])
    controller = make_controller(name)
    if phi_ref_schedule and hasattr(controller, 'config'):
        controller.config['phi_ref_schedule'] = phi_ref_schedule
    angle_mode = getattr(controller, 'input_mode', 'angle') == 'angle'
    obs = env.reset(case['speed'], roll_rad=math.radians(case['roll_deg']))
    controller.reset()
    renderer = mujoco.Renderer(env.model, height=height, width=width)
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 3.2, 150, -12
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 15)
    except OSError:
        font = ImageFont.load_default()
    frames, next_frame, fallen = [], 0., None
    for _ in range(round(case['duration'] / env.control_dt)):
        phase = (obs.time_s - case['pulse_start']) / case['pulse_width']
        pulse = case['pulse_Nm'] * .5 * (1 - math.cos(2 * math.pi * phase)) if 0 <= phase <= 1 else 0.
        env.set_disturbance(torque_world_Nm=pulse * env.data.xmat[env.chassis].reshape(3, 3)[:, 0])
        if fallen is None:
            command = controller.update(obs)
            c = getattr(controller, 'config', {})
            obs = (env.step_angle(command, kp_Nm_rad=c['servo_kp_Nm_rad'], kd_Nm_s_rad=c['servo_kd_Nm_s_rad'])
                   if angle_mode else env.step(command))
            if abs(obs.roll_rad) >= FALL_ROLL_RAD or obs.body_ground_contacts:
                fallen = obs.time_s
        else:
            obs = env.step(0.)
            obs = env.observe()
        if obs.time_s + 1e-9 >= next_frame:
            camera.lookat[:] = env.data.xpos[env.chassis]
            renderer.update_scene(env.data, camera=camera)
            frame = Image.fromarray(renderer.render().copy())
            draw = ImageDraw.Draw(frame)
            draw.rectangle((0, 0, width, 70), fill=(20, 23, 28))
            ref = math.degrees(getattr(controller, 'phi_ref', 0.))
            lines = [f'{NAMES[name]} | {case["speed"]:g} m/s | t = {obs.time_s:4.2f} s',
                     f'roll {math.degrees(obs.roll_rad):+6.2f} deg (ref {ref:+.1f})  steer {math.degrees(obs.steer_rad):+5.2f} deg',
                     f'FALL at {fallen:.2f} s' if fallen else
                     (f'disturbance {pulse:5.1f} Nm' if pulse else f'servo torque {obs.applied_steering_torque_Nm:+5.2f} Nm')]
            for j, line in enumerate(lines):
                draw.text((10, 4 + j * 21), line, font=font,
                          fill=(255, 105, 90) if j == 2 and fallen else (240, 240, 240))
            frames.append(np.asarray(frame))
            next_frame += 1 / fps
    renderer.close()
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=4.)
    parser.add_argument('--roll', type=float, default=3.)
    parser.add_argument('--pulse', type=float, default=0.)
    parser.add_argument('--duration', type=float, default=6.)
    parser.add_argument('--phi-ref', type=float, nargs='*', default=None,
                        help='Roll-reference schedule as time_s deg pairs, e.g. 1 5 4 0.')
    parser.add_argument('--controllers', nargs='+', default=['lqi_tuned', 'zero'])
    parser.add_argument('--fps', type=int, default=25)
    parser.add_argument('--width', type=int, default=480)
    parser.add_argument('--height', type=int, default=360)
    parser.add_argument('--output', type=Path, default=ROOT / 'results/lqi_videos/lqi.mp4')
    args = parser.parse_args()
    _CONFIGS.update(controller_configs())
    schedule = None
    if args.phi_ref:
        schedule = [[args.phi_ref[i], math.radians(args.phi_ref[i + 1])] for i in range(0, len(args.phi_ref), 2)]
    case = scenario(args.speed, roll_deg=args.roll, pulse_Nm=args.pulse, duration=args.duration)
    panels = [frames_for(name, case, args.width, args.height, args.fps, schedule) for name in args.controllers]
    count = min(len(p) for p in panels)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not shutil.which('ffmpeg'):
        raise RuntimeError('ffmpeg is required to write MP4.')
    with tempfile.TemporaryDirectory() as tmp:
        for i in range(count):
            Image.fromarray(np.hstack([p[i] for p in panels])).save(f'{tmp}/{i:05d}.png')
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(args.fps), '-i', f'{tmp}/%05d.png',
                        '-pix_fmt', 'yuv420p', '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', str(args.output)], check=True)
        Image.fromarray(np.hstack([p[min(count - 1, int(1.5 * args.fps))] for p in panels])).save(
            args.output.with_suffix('.png'))
    print('Saved', args.output)


if __name__ == '__main__':
    main()
