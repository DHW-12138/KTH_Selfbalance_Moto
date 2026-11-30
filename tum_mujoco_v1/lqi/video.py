"""Straight-line LQI videos: 3D chase view with the target line and trail, plus live curves.

Per-speed video (3D left, six signal strips right):
  MUJOCO_GL=egl .venv/bin/python -m lqi.video single --speed 8 --output results/lqi_videos/v8.mp4
Overview grid of several speeds (3D only):
  MUJOCO_GL=egl .venv/bin/python -m lqi.video grid --speeds 1.5 4 8 12.5
Disturbance defaults: 40 Nm roll-torque pulse + 200 N sideways push, 0.2 s, at 2 s.
Use MUJOCO_GL=osmesa without a GPU. Requires ffmpeg.
"""
import argparse
import math
import shutil
import subprocess
import tempfile
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402

from balance_env import BalanceEnv  # noqa: E402
from lqi import actuator  # noqa: E402
from lqi.controller import GainScheduledLQI, load_config  # noqa: E402
from lqi.simulate import FALL_ROLL_RAD, disturbance, scenario  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
LINE_RGBA = np.array([.15, .75, .35, 1.], dtype=np.float32)
TRAIL_RGBA = np.array([.92, .42, .2, 1.], dtype=np.float32)
BLUE, ORANGE, INK, MUTED = '#2a78d6', '#eb6834', '#0b0b0b', '#898781'


def simulate(speed, duration, pulse, push, start, fps, path_hold=True):
    """Run the closed loop; return samples (1 kHz) and 3D frames' state snapshots."""
    config = load_config()
    env = BalanceEnv(speed=speed, torque_limit_Nm=config.get('servo_torque_limit_Nm', 10.))
    if not path_hold:
        config['path_hold'] = {'enabled': False}
    controller = GainScheduledLQI(config)
    case = scenario(speed, duration=duration, pulse_Nm=pulse, lateral_N=push, pulse_start=start)
    act = actuator.actuator_config(config)
    actuator.apply(env, act)
    obs = env.reset(speed)
    controller.reset()
    samples, snapshots, next_frame, fallen = [], [], 0., None
    for _ in range(round(duration / env.control_dt)):
        torque, force = disturbance(env, case, obs.time_s)
        if fallen is None:
            target = controller.update(obs)
            obs = env.step(actuator.limit(env, actuator.servo_torque(env, target, config), act))
            if abs(obs.roll_rad) >= FALL_ROLL_RAD or obs.body_ground_contacts:
                fallen = obs.time_s
        else:
            obs = env.step(0.)
        t = controller.telemetry()
        samples.append([obs.time_s, math.degrees(obs.roll_rad), math.degrees(t.get('lqi_phi_ref_rad', 0.)),
                        math.degrees(obs.steer_rad), obs.y_m, math.degrees(obs.yaw_rad),
                        t.get('lqi_u_cmd_rad_s', 0.), obs.applied_steering_torque_Nm, torque, force,
                        obs.forward_speed_m_s, obs.x_m])
        if obs.time_s + 1e-9 >= next_frame:
            snapshots.append((obs.time_s, env.data.qpos.copy(), env.data.qvel.copy(), fallen))
            next_frame += 1 / fps
    return env, np.array(samples), snapshots


def render_3d(env, samples, snapshots, width, height, label):
    # Planes collide as infinite planes; size is visual only, so a render copy
    # gets a longer road for fast runs (simulation is already finished).
    model = mujoco.MjModel.from_xml_path(str(ROOT / 'models/motorcycle_tire_forces.xml'))
    road = model.geom('road').id
    model.geom_size[road, :2] = [600., 60.]
    renderer = mujoco.Renderer(model, height=height, width=width)
    camera = mujoco.MjvCamera()
    camera.distance, camera.azimuth, camera.elevation = 4.6, 25., -18.
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 14)
        bold = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 15)
    except OSError:
        font = bold = ImageFont.load_default()
    data = mujoco.MjData(model)
    frames = []
    for t, qpos, qvel, fallen in snapshots:
        data.qpos[:], data.qvel[:] = qpos, qvel
        mujoco.mj_forward(model, data)
        camera.lookat[:] = data.xpos[env.chassis]
        renderer.update_scene(data, camera=camera)
        scene = renderer.scene
        x_now = data.xpos[env.chassis, 0]

        def segment(a, b, width_m, rgba):
            if scene.ngeom >= scene.maxgeom:
                return
            geom = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.eye(3).ravel(), rgba)
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, width_m, np.asarray(a, float), np.asarray(b, float))
            scene.ngeom += 1

        segment([x_now - 30, 0, .004], [x_now + 60, 0, .004], .012, LINE_RGBA)
        past = samples[(samples[:, 0] <= t)][::100]
        for p, q in zip(past[:-1], past[1:]):
            segment([p[11], p[4], .008], [q[11], q[4], .008], .018, TRAIL_RGBA)
        frame = Image.fromarray(renderer.render().copy())
        draw = ImageDraw.Draw(frame)
        row = samples[min(len(samples) - 1, max(0, int(round(t * 1000)) - 1))]
        draw.rectangle((0, 0, width, 64), fill=(20, 23, 28))
        draw.text((10, 4), f'{label}   t = {t:5.2f} s   v = {row[10]:.2f} m/s', font=bold, fill=(240, 240, 240))
        draw.text((10, 25), f'roll {row[1]:+6.2f} deg   ref {row[2]:+5.2f}   y {row[4]:+6.3f} m   yaw {row[5]:+6.2f} deg',
                  font=font, fill=(220, 220, 220))
        if fallen:
            status, color = f'FALL at {fallen:.2f} s', (255, 105, 90)
        elif abs(row[8]) > 1e-6 or abs(row[9]) > 1e-6:
            status, color = f'DISTURBANCE: roll torque {row[8]:5.1f} Nm, side push {row[9]:5.1f} N', (255, 196, 80)
        else:
            status, color = 'green line: target straight line   orange: path driven', (170, 210, 170)
        draw.text((10, 44), status, font=font, fill=color)
        frames.append(np.asarray(frame))
    renderer.close()
    return frames


def render_curves(samples, snapshots, width, height):
    """Six strips revealed up to the current frame time; axes fixed for the run."""
    dpi = 100
    fig, axs = plt.subplots(3, 2, figsize=(width / dpi, height / dpi), dpi=dpi, sharex=True)
    fig.patch.set_facecolor('#fcfcfb')
    spec = [((1, 2), ('roll', 'phi_ref'), 'Roll (deg)'), ((3,), ('steer',), 'Steer angle (deg)'),
            ((4,), ('y',), 'Lateral offset y (m)'), ((5,), ('yaw',), 'Heading (deg)'),
            ((6,), ('u_cmd',), 'Steer-rate cmd (rad/s)'), ((7,), ('servo',), 'Servo torque (Nm)')]
    lines, duration = [], samples[-1, 0]
    for ax, (columns, names, title) in zip(axs.flat, spec):
        group = []
        for column, name, color, style in zip(columns, names, [BLUE, ORANGE], ['-', '--']):
            line, = ax.plot([], [], style, color=color, lw=1.4, label=name)
            group.append((line, column))
        values = samples[:, list(columns)]
        low, high = float(values.min()), float(values.max())
        pad = max(.1 * (high - low), 1e-3)
        ax.set(xlim=(0, duration), ylim=(low - pad, high + pad))
        ax.set_title(title, fontsize=8, loc='left', color=INK)
        ax.tick_params(labelsize=7, colors=MUTED)
        ax.grid(color='#e1e0d9', lw=.5)
        for spine in ('top', 'right'):
            ax.spines[spine].set_visible(False)
        ax.axvspan(*_disturbance_window(samples), color='#fab219', alpha=.15, lw=0)
        if len(columns) > 1:
            ax.legend(fontsize=7, loc='upper right', frameon=False)
        lines.append(group)
    for ax in axs[-1]:
        ax.set_xlabel('Time (s)', fontsize=8, color='#52514e')
    fig.tight_layout(pad=.6)
    frames = []
    for t, *_ in snapshots:
        shown = samples[samples[:, 0] <= t + 1e-9]
        for group in lines:
            for line, column in group:
                line.set_data(shown[:, 0], shown[:, column])
        fig.canvas.draw()
        frames.append(np.asarray(fig.canvas.buffer_rgba())[:, :, :3].copy())
    plt.close(fig)
    return frames


def _disturbance_window(samples):
    active = samples[(np.abs(samples[:, 8]) > 1e-9) | (np.abs(samples[:, 9]) > 1e-9), 0]
    return (float(active[0]), float(active[-1])) if len(active) else (0., 0.)


def encode(frames, fps, output):
    if not shutil.which('ffmpeg'):
        raise RuntimeError('ffmpeg is required to write MP4.')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        for i, frame in enumerate(frames):
            Image.fromarray(frame).save(f'{tmp}/{i:05d}.png')
        subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', f'{tmp}/%05d.png',
                        '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '23',
                        '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', str(output)], check=True)
    Image.fromarray(frames[min(len(frames) - 1, int(len(frames) * .3))]).save(output.with_suffix('.png'))
    print('Saved', output, flush=True)


def duration_for(speed):
    return 30. if speed <= 2. else 20. if speed <= 3. else 15.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['single', 'grid'])
    parser.add_argument('--speed', type=float, default=8.)
    parser.add_argument('--speeds', type=float, nargs='+', default=[1.5, 4., 8., 12.5])
    parser.add_argument('--duration', type=float)
    parser.add_argument('--pulse', type=float, default=40.)
    parser.add_argument('--push', type=float, default=200.)
    parser.add_argument('--start', type=float, default=2.)
    parser.add_argument('--fps', type=int, default=20)
    parser.add_argument('--balance-only', action='store_true', help='Disable the straight-line outer loop.')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    hold = not args.balance_only
    tag = 'LQI + straight-line hold' if hold else 'LQI balance only'
    if args.mode == 'single':
        duration = args.duration or duration_for(args.speed)
        env, samples, snapshots = simulate(args.speed, duration, args.pulse, args.push, args.start, args.fps, hold)
        view = render_3d(env, samples, snapshots, 720, 540, f'{tag} | {args.speed:g} m/s')
        curves = render_curves(samples, snapshots, 640, 540)
        frames = [np.hstack([a, b]) for a, b in zip(view, curves)]
        encode(frames, args.fps, args.output or ROOT / f'results/lqi_videos/straight_v{args.speed:g}.mp4')
    else:
        duration = args.duration or 20.
        panels = []
        for speed in args.speeds:
            env, samples, snapshots = simulate(speed, duration, args.pulse, args.push, args.start, args.fps, hold)
            panels.append(render_3d(env, samples, snapshots, 640, 400, f'{speed:g} m/s'))
        count = min(len(p) for p in panels)
        columns = 2
        rows = [np.hstack([p[i] for p in panels[r:r + columns]]) for i in range(count)
                for r in range(0, len(panels), columns)]
        per_frame = math.ceil(len(panels) / columns)
        frames = [np.vstack(rows[i * per_frame:(i + 1) * per_frame]) for i in range(count)]
        encode(frames, args.fps, args.output or ROOT / 'results/lqi_videos/straight_overview.mp4')


if __name__ == '__main__':
    main()
