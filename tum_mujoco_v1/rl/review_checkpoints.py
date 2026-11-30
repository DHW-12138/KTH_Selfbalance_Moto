"""Evaluate saved checkpoints on the same deterministic initial condition."""
import argparse
import json
from pathlib import Path

import torch
from stable_baselines3 import PPO
from gym_env import MotorcycleEnv
from evaluate import evaluate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    run = args.run.resolve()
    config = json.loads((run / 'config.json').read_text())
    from datetime import datetime
    output = run / ('checkpoint_review_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    output.mkdir(exist_ok=True)
    torch.set_num_threads(1)
    print('Checkpoint review uses the current initialization, not historical reset.', flush=True)
    print('Initializing checkpoint review...', flush=True)
    env = MotorcycleEnv(speed=config['speed'], duration=config['duration'],
                        initial_roll_deg=config.get('initial_roll_deg', 2.0),
                        initial_steer_deg=config.get('initial_steer_deg', 0.5))
    results = []
    try:
        results.append(evaluate(env, None, 'zero', output))
        paths = sorted((run / 'checkpoints').glob('ppo_*_steps.zip'),
                       key=lambda p: int(p.stem.split('_')[1]))
        if (run / 'final.zip').exists():
            paths.append(run / 'final.zip')
        for path in paths:
            policy = PPO.load(str(path), device='cpu')
            result = evaluate(env, policy, path.stem, output)
            result['model'] = str(path)
            results.append(result)
        (output / 'summary.json').write_text(json.dumps(results, indent=2) + '\n')
        print('Review saved:', output, flush=True)
    finally:
        env.close()


if __name__ == '__main__':
    main()
