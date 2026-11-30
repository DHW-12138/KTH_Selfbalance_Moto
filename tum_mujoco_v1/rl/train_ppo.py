"""Train CPU PPO with controlled exploration and independent policy evaluation."""
import argparse
import hashlib
import json
from datetime import datetime
from pathlib import Path

import torch
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.monitor import Monitor

from gym_env import MotorcycleEnv
from paired_evaluation import PairedInitialStates, evaluate_suite

ROOT = Path(__file__).resolve().parents[1]


class PolicyEvaluationCallback(BaseCallback):
    def __init__(self, eval_env, output, frequency):
        super().__init__()
        self.eval_env = eval_env
        self.output = output
        self.frequency = frequency
        self.best_rank = None
        self.history = []

    def assess(self, label):
        folder = self.output / 'assessments' / label
        folder.mkdir(parents=True, exist_ok=True)
        result = evaluate_suite(self.eval_env, self.model, folder)
        result['timesteps'] = self.model.num_timesteps
        result['label'] = label
        # Prioritize survival time; use reward only to break ties.
        rank = (round(result['mean_duration_s'], 6), round(result['min_duration_s'], 6), result['mean_reward'])
        if self.best_rank is None or rank > self.best_rank:
            self.best_rank = rank
            best_dir = self.output / 'best'
            best_dir.mkdir(exist_ok=True)
            self.model.save(str(best_dir / 'best_model'))
            (best_dir / 'metrics.json').write_text(json.dumps(result, indent=2) + '\n')
            print('Best evaluated policy updated:', best_dir / 'best_model.zip', flush=True)
        self.history.append(result)
        (self.output / 'evaluation_history.json').write_text(json.dumps(self.history, indent=2) + '\n')
        self.logger.record('eval/survival_s', result['mean_duration_s'])
        self.logger.record('eval/reward', result['mean_reward'])

    def _on_training_start(self):
        # Include the untrained policy so regression is visible.
        self.assess('initial')

    def _on_step(self):
        if self.num_timesteps % 128 == 0:
            print(f'Collected {self.num_timesteps} policy steps', flush=True)
        if self.num_timesteps % self.frequency == 0:
            self.assess(f'step_{self.num_timesteps}')
        return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--steps', type=int, default=10240)
    parser.add_argument('--speed', type=float, default=4.0)
    parser.add_argument('--duration', type=float, default=5.0)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--initial-roll-deg', type=float, default=2.0)
    parser.add_argument('--initial-steer-deg', type=float, default=0.5)
    parser.add_argument('--log-std-init', type=float, default=-1.5)
    parser.add_argument('--eval-freq', type=int, default=1024)
    args = parser.parse_args()
    if args.steps <= 0 or args.eval_freq <= 0:
        parser.error('--steps and --eval-freq must be positive.')
    if not float('-inf') < args.log_std_init < float('inf'):
        parser.error('--log-std-init must be finite.')
    torch.set_num_threads(1)
    output = ROOT / 'results/rl' / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True, exist_ok=False)
    config = {**vars(args), 'reward_version': 'positive_survival_v2',
              'initialization_version': 'upright_preparation_v2',
              'policy_selection': 'mean survival, minimum survival, then mean reward',
              'training_initialization': 'mirrored episode pairs v1',
              'evaluation_scope': 'six fixed mirrored initial states; not a generalization test'}
    (output / 'config.json').write_text(json.dumps(config, indent=2) + '\n')
    sources = ['rl/gym_env.py', 'rl/train_ppo.py', 'rl/paired_evaluation.py', 'balance_env.py',
               'configs/motorcycle.json', 'configs/tire_forces.json',
               'configs/suspension.json', 'models/motorcycle_tire_forces.xml']
    hashes = {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in sources}
    (output / 'source_hashes.json').write_text(json.dumps(hashes, indent=2) + '\n')
    print('Output directory:', output, flush=True)
    print('Initializing training physics...', flush=True)
    env = Monitor(PairedInitialStates(MotorcycleEnv(speed=args.speed, duration=args.duration,
                              initial_roll_deg=args.initial_roll_deg,
                              initial_steer_deg=args.initial_steer_deg)),
                  filename=str(output / 'monitor.csv'))
    eval_env = None
    try:
        print('Initializing independent evaluation physics...', flush=True)
        eval_env = MotorcycleEnv(speed=args.speed, duration=args.duration,
                              initial_roll_deg=args.initial_roll_deg,
                              initial_steer_deg=args.initial_steer_deg)
        baseline_dir = output / 'baseline'
        baseline_dir.mkdir()
        baseline = evaluate_suite(eval_env, None, baseline_dir)
        (baseline_dir / 'summary.json').write_text(json.dumps(baseline, indent=2) + '\n')
        model = PPO('MlpPolicy', env, learning_rate=3e-4, n_steps=512,
                    batch_size=64, n_epochs=5, gamma=.995, gae_lambda=.95,
                    ent_coef=0., policy_kwargs={'net_arch': [64, 64],
                                               'log_std_init': args.log_std_init},
                    device='cpu', seed=args.seed, verbose=1)
        model.set_logger(configure(str(output), ['stdout', 'csv']))
        evaluation = PolicyEvaluationCallback(eval_env, output, args.eval_freq)
        checkpoint = CheckpointCallback(save_freq=2048,
                        save_path=str(output / 'checkpoints'), name_prefix='ppo')
        print('Starting PPO training...', flush=True)
        try:
            model.learn(total_timesteps=args.steps,
                        callback=[evaluation, checkpoint], log_interval=1)
        except KeyboardInterrupt:
            model.save(str(output / 'interrupted'))
            print('Interrupted policy saved:', output / 'interrupted.zip', flush=True)
            return
        # Periodic callbacks run during collection; assess again after final updates.
        model.save(str(output / 'final'))
        evaluation.assess('final_after_update')
        print('Training finished. Final policy:', output / 'final.zip', flush=True)
        print('Best evaluated policy:', output / 'best/best_model.zip', flush=True)
        print('Evaluation covers six mirrored initial states only.', flush=True)
    finally:
        env.close()
        if eval_env is not None:
            eval_env.close()


if __name__ == '__main__':
    main()
