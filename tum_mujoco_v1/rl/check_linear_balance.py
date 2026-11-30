"""Identify local torque dynamics and validate discrete LQR on the nonlinear model."""
import argparse
import csv
import hashlib
import json
import sys
from datetime import datetime
from pathlib import Path

import mujoco
import numpy as np
def solve_discrete_are(a, b, q, r):
    """Solve the discrete Riccati equation by converged value iteration."""
    p = q.copy()
    for _ in range(50000):
        next_p = q + a.T @ p @ a - a.T @ p @ b @ np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a)
        next_p = (next_p + next_p.T) / 2
        if np.linalg.norm(next_p-p) <= 1e-10 * max(1., np.linalg.norm(next_p)):
            return next_p
        p = next_p
    raise np.linalg.LinAlgError('Riccati iteration did not converge.')

ROOT = Path(__file__).resolve().parents[1]
if not (ROOT / 'balance_env.py').exists():
    ROOT = Path('/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1')
sys.path.insert(0, str(ROOT))
from balance_env import BalanceEnv

NAMES = ['roll_rad', 'roll_rate_rad_s', 'steer_rad', 'steer_rate_rad_s',
         'yaw_rate_rad_s', 'lateral_speed_m_s', 'front_alpha_rad', 'rear_alpha_rad']
SCALE = np.array([.05, .5, .05, .5, .5, .2, .05, .05])


def state(env, obs):
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(env.model, env.data, mujoco.mjtObj.mjOBJ_BODY,
                            env.chassis, velocity, 0)
    lateral = env.data.xmat[env.chassis].reshape(3, 3)[:, 1]
    return np.array([obs.roll_rad, obs.roll_rate_rad_s, obs.steer_rad,
                     obs.steer_rate_rad_s, obs.yaw_rate_rad_s,
                     velocity[3:] @ lateral, env.tires.alpha_state['front'],
                     env.tires.alpha_state['rear']])


def advance(env, torque):
    for _ in range(10):
        obs = env.step(float(torque))
        if abs(obs.roll_rad) >= np.deg2rad(30) or obs.body_ground_contacts:
            return obs, True
    return obs, False


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=sorted({k for r in rows for k in r}))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=5.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    out = args.output or ROOT / 'results/linear_balance' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True, exist_ok=False)
    env = BalanceEnv(speed=4.)
    rng = np.random.default_rng(20261025)
    samples = []
    # Mirror each excitation sequence to check odd symmetry in the local model.
    for trial in range(5):
        roll = rng.uniform(.15, .5)
        steer = rng.uniform(-.15, .15)
        torques = np.repeat(rng.uniform(-.5, .5, 20), 4)
        for sign in (1, -1):
            obs = env.reset(speed=4., roll_rad=np.deg2rad(sign * roll),
                            steer_rad=np.deg2rad(sign * steer))
            rows = []
            for torque in sign * torques:
                before = state(env, obs)
                obs, fallen = advance(env, torque)
                after = state(env, obs)
                samples.append((trial, before, torque, after))
                rows.append(obs.to_dict() | dict(trial=trial, input_Nm=float(torque)))
                if fallen or abs(obs.roll_rad) > np.deg2rad(5):
                    break
            write_csv(out / f'identification_{trial}_{sign}.csv', rows)
        print(f'Identification pair {trial + 1}/5 collected', flush=True)
    np.savez(out / 'identification.npz', trial=np.array([r[0] for r in samples]),
             x=np.array([r[1] for r in samples]), u=np.array([r[2] for r in samples]),
             next_x=np.array([r[3] for r in samples]))
    models = {}
    for dimension in (4, 8):
        training = [r for r in samples if r[0] < 4]
        validation = [r for r in samples if r[0] == 4]
        def arrays(rows):
            x = np.array([r[1][:dimension] / SCALE[:dimension] for r in rows])
            u = np.array([r[2] for r in rows])[:, None]
            y = np.array([r[3][:dimension] / SCALE[:dimension] for r in rows])
            return np.column_stack([x, u]), y
        z, y = arrays(training)
        zv, yv = arrays(validation)
        coefficients = np.linalg.lstsq(z, y, rcond=1e-8)[0]
        a, b = coefficients[:dimension].T, coefficients[dimension:].T
        q = np.diag(([20., 1., 2., .2] + [0.1, .1, .05, .05])[:dimension])
        try:
            p = solve_discrete_are(a, b, q, np.array([[.05]]))
            k = np.linalg.solve(np.array([[.05]]) + b.T @ p @ b, b.T @ p @ a)
            closed = np.linalg.eigvals(a - b @ k)
            models[str(dimension)] = dict(A=a.tolist(), B=b.tolist(), K_scaled=k.tolist(),
                K_physical=(k / SCALE[:dimension]).tolist(), state_names=NAMES[:dimension],
                scales=SCALE[:dimension].tolist(), open_loop_eigenvalues=[[float(v.real), float(v.imag)] for v in np.linalg.eigvals(a)],
                closed_loop_spectral_radius=float(np.max(np.abs(closed))),
                validation_rmse_physical=(np.sqrt(np.mean((zv @ coefficients - yv)**2, axis=0))*SCALE[:dimension]).tolist(),
                increment_relative_error=float(np.linalg.norm(zv @ coefficients-yv)/max(np.linalg.norm(yv-zv[:,:dimension]),1e-12)),
                design_Q=q.tolist(), design_R=.05, design_dt_s=.01)
        except np.linalg.LinAlgError as error:
            models[str(dimension)] = dict(error=str(error))
    (out / 'identified_models.json').write_text(json.dumps(models, indent=2)+'\n')
    results = []
    for controller in ['zero'] + [f'lqr_{n}' for n in (4, 8) if 'K_scaled' in models[str(n)]]:
        for roll in (1., -1.):
            obs = env.reset(speed=4., roll_rad=np.deg2rad(roll))
            rows = [obs.to_dict() | dict(command_Nm=0.)]
            saturated = 0
            while obs.time_s < args.duration - 1e-9:
                torque = 0.
                if controller != 'zero':
                    n = int(controller.split('_')[1])
                    torque = float((-np.array(models[str(n)]['K_scaled']) @ (state(env, obs)[:n]/SCALE[:n])).item())
                saturated += int(abs(torque) > 10)
                obs, fallen = advance(env, np.clip(torque, -10, 10))
                rows.append(obs.to_dict() | dict(command_Nm=float(np.clip(torque,-10,10))))
                if fallen:
                    break
            result = dict(controller=controller, initial_roll_deg=roll,
                duration_s=obs.time_s, reason='fall' if fallen else 'time_limit',
                final_roll_deg=float(np.degrees(obs.roll_rad)),
                max_abs_roll_deg=max(abs(np.degrees(r['roll_rad'])) for r in rows),
                max_abs_steer_deg=max(abs(np.degrees(r['steer_rad'])) for r in rows),
                max_abs_torque_Nm=max(abs(r['applied_steering_torque_Nm']) for r in rows),
                saturated_decisions=saturated, final_speed_m_s=obs.forward_speed_m_s,
                max_abs_yaw_deg=max(abs(np.degrees(r['yaw_rad'])) for r in rows))
            results.append(result)
            write_csv(out / f'{controller}_{roll:+g}.csv', rows)
            (out / 'summary.json').write_text(json.dumps(results,indent=2)+'\n')
            print(json.dumps(result), flush=True)
    sources = ['balance_env.py','tire_forces.py','configs/motorcycle.json',
               'configs/tire_forces.json','configs/suspension.json','models/motorcycle_tire_forces.xml']
    (out/'source_hashes.json').write_text(json.dumps({p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in sources},indent=2)+'\n')
    print('Output:',out,flush=True)


if __name__ == '__main__':
    main()
