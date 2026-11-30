"""Mirrored episode initialization and deterministic policy diagnostics."""
import csv
import json
from pathlib import Path

import gymnasium as gym
import numpy as np

CASES = [(1.0, 0.0), (-1.0, 0.0), (2.0, 0.5),
         (-2.0, -0.5), (1.0, -0.5), (-1.0, 0.5)]


class PairedInitialStates(gym.Wrapper):
    """Alternate random initial angles with their exact mirror angles."""
    def __init__(self, env):
        super().__init__(env)
        self.pending = None

    def reset(self, *, seed=None, options=None):
        # An explicit seed starts a new reproducible pair sequence.
        if seed is not None or options is not None:
            self.pending = None
        if self.pending is not None:
            angles = self.pending
            self.pending = None
            return self.env.reset(options=angles)
        observation, info = self.env.reset(seed=seed, options=options)
        if options is None:
            self.pending = {
                'roll_deg': -float(np.degrees(info['roll_rad'])),
                'steer_deg': -float(np.degrees(info['steer_rad'])),
            }
        return observation, info


def evaluate_suite(env, policy, output):
    """Use identical initial states for all policies and retain full traces."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    results = []
    for index, (roll, steer) in enumerate(CASES):
        observation, info = env.reset(seed=123, options={
            'roll_deg': roll, 'steer_deg': steer})
        rows = [dict(info)]
        total_reward = 0.0
        early_torque = []
        while True:
            action = (np.zeros(1, dtype=np.float32) if policy is None else
                      policy.predict(observation, deterministic=True)[0])
            observation, reward, terminated, truncated, info = env.step(action)
            rows.append(dict(info))
            total_reward += reward
            if info['time_s'] <= 0.2 + 1e-8:
                early_torque.append(info['applied_steering_torque_Nm'])
            if terminated or truncated:
                break
        with (output / f'case_{index}.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=sorted({k for r in rows for k in r}))
            writer.writeheader()
            writer.writerows(rows)
        result = dict(roll_deg=roll, steer_deg=steer, duration_s=info['time_s'],
                      reason=info['termination_reason'], reward=total_reward,
                      early_mean_torque_Nm=float(np.mean(early_torque)))
        results.append(result)
        print('Mirrored evaluation:', json.dumps(result), flush=True)
    summary = {
        'mean_duration_s': float(np.mean([r['duration_s'] for r in results])),
        'min_duration_s': min(r['duration_s'] for r in results),
        'mean_reward': float(np.mean([r['reward'] for r in results])),
        'completed_fraction': float(np.mean([r['reason'] == 'time_limit' for r in results])),
        'mean_abs_pair_torque_sum_Nm': float(np.mean([
            abs(results[i]['early_mean_torque_Nm'] + results[i + 1]['early_mean_torque_Nm'])
            for i in range(0, len(results), 2)])),
        'cases': results,
    }
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    return summary


def main():
    import argparse
    from datetime import datetime
    import torch
    from stable_baselines3 import PPO
    from gym_env import MotorcycleEnv
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('model', type=Path)
    args = parser.parse_args()
    model_path = args.model.resolve()
    if not model_path.is_file():
        parser.error(f'Policy not found: {model_path}')
    config_path = next((p / 'config.json' for p in model_path.parents
                        if (p / 'config.json').is_file()), None)
    if config_path is None:
        parser.error('No run config.json found.')
    config = json.loads(config_path.read_text())
    if config.get('initialization_version') != 'upright_preparation_v2':
        print('Warning: legacy policy evaluated with current initialization.', flush=True)
    torch.set_num_threads(1)
    output = config_path.parent / 'paired_evaluation' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    env = MotorcycleEnv(speed=config['speed'], duration=config['duration'])
    try:
        evaluate_suite(env, None, output / 'zero')
        evaluate_suite(env, PPO.load(model_path, device='cpu'), output / 'ppo')
        print('Evaluation output:', output, flush=True)
    finally:
        env.close()


if __name__ == '__main__':
    main()
