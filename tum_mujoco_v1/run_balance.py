"""Run the balance-control interface; zero steering torque by default."""
import argparse
import csv
import importlib
import math
import time
import threading
import sys
import json
from queue import SimpleQueue, Empty
from contextlib import nullcontext
from pathlib import Path

from balance_env import BalanceEnv


class ViewerKeys:
    """Viewer thread enqueues keys; only the simulation thread changes state."""
    def __init__(self):
        self.requests = SimpleQueue()

    def __call__(self, keycode):
        if keycode in (ord('R'), ord('r')):
            self.requests.put('reset')
        elif keycode == 32:
            self.requests.put('toggle_pause')

    def drain(self):
        actions = []
        while True:
            try:
                actions.append(self.requests.get_nowait())
            except Empty:
                return actions


def restart_experiment(env, controller_module, speed):
    reset = getattr(controller_module, 'reset', None) if controller_module else None
    if callable(reset):
        reset()
    elif controller_module:
        print('Controller has no reset() hook: vehicle resets, controller history may persist.', flush=True)
    return env.reset(speed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed', type=float, default=8.)
    parser.add_argument('--duration', type=float, default=10.)
    parser.add_argument('--control-dt', type=float, default=.001)
    parser.add_argument('--physics-dt', type=float, default=.00005)
    parser.add_argument('--torque-limit', type=float, default=10.)
    parser.add_argument('--input-mode', choices=['torque', 'angle'], default='torque')
    parser.add_argument('--angle-kp', type=float, default=5000.)
    parser.add_argument('--angle-kd', type=float, default=50.)
    parser.add_argument('--controller', help='Python module:function, called as function(observation). Returns Nm in torque mode, radians in angle mode.')
    parser.add_argument('--roll-torque', type=float, default=0., help='Peak external chassis roll disturbance, Nm.')
    parser.add_argument('--pulse-start', type=float, default=1.)
    parser.add_argument('--pulse-duration', type=float, default=.2)
    parser.add_argument('--stdin-controls', action='store_true', help='Read pause/resume/reset commands from stdin for the dashboard.')
    parser.add_argument('--hold', action='store_true', help='Keep the viewer open after the run.')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent/'results/balance_interface/trajectory.csv')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration <= 0:
        parser.error('duration must be finite and positive.')
    if not all(math.isfinite(v) for v in [args.roll_torque,args.pulse_start,args.pulse_duration]) or args.pulse_start<0 or args.pulse_duration<=0:
        parser.error('Use finite disturbance values, nonnegative start and positive width.')
    if args.roll_torque and args.pulse_start+args.pulse_duration>args.duration:
        parser.error('Disturbance must end within the run.')
    controller = None
    controller_module = None
    if args.controller:
        module, name = args.controller.split(':', 1)
        controller_module = importlib.import_module(module)
        controller = getattr(controller_module, name)
        if not callable(controller):
            parser.error('Controller must be callable.')
    # Optional controller signals (e.g. LQI gains/integral) appended to the CSV.
    telemetry_fields = list(getattr(controller_module, 'TELEMETRY_FIELDS', []))
    telemetry = getattr(controller_module, 'telemetry', None) if telemetry_fields else None
    env = BalanceEnv(args.control_dt, args.physics_dt, args.speed, args.torque_limit)
    print(f'Control period={env.control_dt:g}s, physics step={env.model.opt.timestep:g}s, '
          f'substeps={env.substeps}, tire update={env.tire_update_dt:g}s; '
          f'input mode={args.input_mode}; controller={args.controller or "none (zero command)"}', flush=True)
    keys = ViewerKeys()
    if args.stdin_controls:
        def read_commands():
            for line in sys.stdin:
                try:
                    action=json.loads(line).get('action')
                    if action in ['pause','resume','reset','stop']:
                        keys.requests.put(action)
                except (ValueError,AttributeError):
                    pass
        threading.Thread(target=read_commands,daemon=True).start()
    if args.headless:
        context = nullcontext(None)
    else:
        import mujoco.viewer
        context = mujoco.viewer.launch_passive(env.model, env.data, key_callback=keys)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    observation = env.observe()
    with context as viewer, args.output.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(observation.to_dict()) + ['input_mode', 'steering_command', 'roll_disturbance_Nm', 'trial_id'] + telemetry_fields, restval='')
        writer.writeheader()
        writer.writerow({**observation.to_dict(), 'input_mode':args.input_mode, 'steering_command':0., 'roll_disturbance_Nm':0., 'trial_id':0})
        if viewer is not None:
            with viewer.lock():
                viewer.cam.distance=3.0
                viewer.cam.azimuth=135
                viewer.cam.elevation=-15
                viewer.cam.lookat[:]=env.data.xpos[env.chassis]
        if viewer is not None:
            print('Click viewer for keyboard focus: R resets the test; Space pauses/resumes; close window to exit.', flush=True)
        start = time.perf_counter()
        next_render = 0.
        steps = 0
        trial_id = 0
        paused = False
        pause_started = 0.
        finished_notice = False
        total_steps = math.ceil(args.duration / env.control_dt)
        while True:
            if viewer is not None and not viewer.is_running():
                break
            stop_requested=False
            for action in keys.drain():
                if action=='stop':
                    stop_requested=True
                    continue
                if action == 'reset':
                    observation = restart_experiment(env, controller_module, args.speed)
                    steps = 0
                    trial_id += 1
                    paused = False
                    finished_notice = False
                    start = time.perf_counter()
                    next_render = 0.
                    writer.writerow({**observation.to_dict(), 'input_mode':args.input_mode,
                                     'steering_command':0., 'roll_disturbance_Nm':0., 'trial_id':trial_id})
                    stream.flush()
                    print(f'Reset: trial {trial_id}, speed {args.speed:g} m/s; disturbance timing restarted.', flush=True)
                elif action in ['pause','resume','toggle_pause'] and steps < total_steps:
                    if (action=='resume' and not paused) or (action=='pause' and paused):
                        continue
                    paused = False if action=='resume' else (True if action=='pause' else not paused)
                    if paused:
                        pause_started = time.perf_counter()
                        stream.flush()
                    else:
                        start += time.perf_counter() - pause_started
                    print('Paused.' if paused else 'Running.', flush=True)
            if stop_requested:
                break
            if steps >= total_steps:
                if not args.hold or (viewer is None and not args.stdin_controls):
                    break
                if not finished_notice:
                    print('Simulation complete. Press R to repeat, or close the viewer to exit.', flush=True)
                    stream.flush()
                    finished_notice = True
                if viewer is not None:
                    viewer.sync()
                time.sleep(1/60)
                continue
            if paused:
                if viewer is not None:
                    viewer.sync()
                time.sleep(1/60)
                continue
            phase=(observation.time_s-args.pulse_start)/args.pulse_duration
            pulse=args.roll_torque*.5*(1-math.cos(2*math.pi*phase)) if 0<=phase<=1 else 0.
            axis=env.data.xmat[env.chassis].reshape(3,3)[:,0]
            env.set_disturbance(torque_world_Nm=pulse*axis)
            command = 0. if controller is None else float(controller(observation))
            observation = (env.step(command) if args.input_mode == 'torque' else
                           env.step_angle(command, kp_Nm_rad=args.angle_kp, kd_Nm_s_rad=args.angle_kd))
            steps += 1
            extra = {k: v for k, v in telemetry().items() if k in telemetry_fields} if telemetry else {}
            writer.writerow({**observation.to_dict(), 'input_mode':args.input_mode,
                             'steering_command':command, 'roll_disturbance_Nm':pulse, 'trial_id':trial_id, **extra})
            if steps % 100 == 0:
                stream.flush()
            if viewer is not None and observation.time_s >= next_render:
                with viewer.lock():
                    viewer.cam.lookat[:]=env.data.xpos[env.chassis]
                viewer.sync()
                next_render = observation.time_s + 1/60
                delay = start + observation.time_s - time.perf_counter()
                if delay > 0:
                    time.sleep(delay)
    print(f'Saved {args.output}; simulated {observation.time_s:.3f}s.', flush=True)


if __name__ == '__main__':
    main()
