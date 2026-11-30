"""Held-out validation of the tuned LQI against the untuned paper design and baselines.

Phases:
  cases       mirrored held-out scenarios at breakpoint and in-between speeds
  robustness  measurement delay, sensor noise and a weaker steering servo
  envelope    largest recoverable 0.2 s roll-torque pulse per speed (bisection)
  training_baseline  untuned paper design scored on the tuning cases (fair before/after)
  path        straight-line hold: disturbances at 1.5-12.5 m/s, return to the line
Apart from training_baseline, none of these cases are used by lqi/tune.py.
"""
import argparse
import csv
import json
from datetime import datetime
from multiprocessing import Pool
from pathlib import Path

from lqi.baselines import Delay, Noise, existing_lqr, zero_torque
from lqi.controller import GainScheduledLQI, load_config
from lqi.design import design_table
from lqi.simulate import run, scenario

ROOT = Path(__file__).resolve().parents[1]
SPEEDS = [1.5, 2., 3., 4., 5., 6., 7., 8., 9., 10., 11., 12., 12.5]
RECORD_SPEEDS = [2., 4., 8., 12.]
PATH_SPEEDS = [1.5, 2., 2.5, 3., 4., 5., 6., 8., 10., 12., 12.5]
PATH_RECORD_SPEEDS = [1.5, 4., 8., 12.5]
PATH_CASES = [('roll3', {'roll_deg': 3.}),
              ('pulse+40', {'pulse_Nm': 40.}), ('pulse-40', {'pulse_Nm': -40.}),
              ('push+200', {'lateral_N': 200.}), ('push-200', {'lateral_N': -200.}),
              ('combined', {'pulse_Nm': 40., 'lateral_N': 200.})]
_ENVS, _CONFIGS = {}, {}


def controller_configs():
    """Balance-only variants (path hold off) plus the full straight-line controller."""
    path = load_config()
    tuned = dict(path, path_hold={'enabled': False})
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    untuned = dict(tuned, **design_table(params, tuned['control_period_s'], tuned['bryson_scales']))
    return {'lqi_tuned': tuned, 'lqi_untuned': untuned, 'lqi_path': path}


def make_controller(name):
    if name == 'lqr_existing':
        return existing_lqr()
    if name == 'zero':
        return zero_torque()
    return GainScheduledLQI(_CONFIGS[name])


def _init():
    _CONFIGS.update(controller_configs())


def _env(limit=None):
    limit = limit or _CONFIGS['lqi_path'].get('servo_torque_limit_Nm', 10.)
    if limit not in _ENVS:
        from balance_env import BalanceEnv
        _ENVS[limit] = BalanceEnv(speed=4., torque_limit_Nm=limit)
    return _ENVS[limit]


def evaluate(job):
    name, case, record, perturbation = job
    sense = None
    if perturbation.get('delay_s'):
        sense = Delay(perturbation['delay_s'])
    if perturbation.get('noise'):
        sense = Noise(seed=perturbation.get('seed', 0))
    env = _env(perturbation.get('torque_limit_Nm'))
    try:
        metrics, rows = run(env, make_controller(name), case, record=record, sense=sense)
    except RuntimeError as error:
        metrics, rows = {'name': case['name'], 'status': 'numerical_error', 'recovered': False,
                         'error': str(error)}, []
    return {'controller': name, 'case': case, 'perturbation': perturbation, **metrics}, rows


def envelope(job):
    """Bisection on pulse amplitude; returns the largest tested recovered amplitude."""
    name, speed, high, steps = job
    low, history = 0., []
    probe = scenario(speed, pulse_Nm=high, pulse_start=1., duration=6., name='envelope')
    result, _ = evaluate((name, probe, False, {}))
    history.append((high, result['recovered']))
    if result['recovered']:
        return {'controller': name, 'speed': speed, 'max_recovered_Nm': high, 'censored': True, 'history': history}
    for _ in range(steps):
        middle = (low + high) / 2
        result, _ = evaluate((name, scenario(speed, pulse_Nm=middle, pulse_start=1., duration=6.,
                                             name='envelope'), False, {}))
        history.append((middle, result['recovered']))
        low, high = (middle, high) if result['recovered'] else (low, middle)
    return {'controller': name, 'speed': speed, 'max_recovered_Nm': low,
            'first_failure_Nm': high, 'censored': False, 'history': history}


def held_out_cases(speed):
    cases = []
    for sign in (1, -1):
        cases += [scenario(speed, roll_deg=3 * sign, duration=8., name=f'roll{3 * sign:+d}'),
                  scenario(speed, pulse_Nm=40 * sign, duration=8., name=f'pulse{40 * sign:+d}'),
                  scenario(speed, phi_ref_deg=3 * sign, duration=8., name=f'ref{3 * sign:+d}')]
    return cases


def save_rows(folder, result, rows):
    if not rows:
        return
    name = f"{result['controller']}_v{result['case']['speed']:g}_{result['case']['name']}"
    tag = '_'.join(f'{k}{v}' for k, v in result['perturbation'].items())
    path = folder / 'trajectories' / f"{name}{'_' + tag if tag else ''}.csv"
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phases', nargs='*', default=['cases', 'robustness', 'envelope'])
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    folder = args.output or ROOT / 'results/lqi_validation' / datetime.now().strftime('%Y%m%d_%H%M%S')
    folder.mkdir(parents=True, exist_ok=True)
    # Separate config per phase set, so a later phase run does not overwrite earlier records.
    (folder / f"config_{'_'.join(args.phases)}.json").write_text(json.dumps(
        {'phases': args.phases, 'speeds': SPEEDS, 'controllers': controller_configs()}, indent=2))
    with Pool(args.workers, initializer=_init) as pool:
        if 'cases' in args.phases:
            jobs = []
            for speed in SPEEDS:
                record = speed in RECORD_SPEEDS
                jobs += [('lqi_tuned', case, record, {}) for case in held_out_cases(speed)]
                jobs += [('lqi_untuned', case, record, {}) for case in held_out_cases(speed)[:3]]
                for name in ['lqr_existing', 'zero']:
                    jobs += [(name, case, record, {}) for case in held_out_cases(speed)[:2]]
            results = []
            for result, rows in pool.imap_unordered(evaluate, jobs):
                save_rows(folder, result, rows)
                results.append(result)
            (folder / 'cases.json').write_text(json.dumps(results, indent=2))
            print('cases:', sum(r['recovered'] for r in results if r['controller'] == 'lqi_tuned'), '/',
                  sum(r['controller'] == 'lqi_tuned' for r in results), 'tuned LQI recovered', flush=True)
        if 'robustness' in args.phases:
            # Weaker servo: half the configured torque limit.
            weak = load_config().get('servo_torque_limit_Nm', 10.) / 2
            perturbations = [{'delay_s': .02}, {'noise': True, 'seed': 0}, {'torque_limit_Nm': weak}]
            jobs = [(name, scenario(speed, roll_deg=3., duration=8., name='roll+3'), speed in (4., 8.), p)
                    for speed in [2., 4., 8., 12.] for p in perturbations for name in ['lqi_tuned', 'lqr_existing']]
            results = []
            for result, rows in pool.imap_unordered(evaluate, jobs):
                save_rows(folder, result, rows)
                results.append(result)
            (folder / 'robustness.json').write_text(json.dumps(results, indent=2))
            print('robustness done', flush=True)
        if 'envelope' in args.phases:
            jobs = [(name, speed, 400., 6) for speed in [1.5, 2., 3., 4., 6., 8., 10., 12.5]
                    for name in ['lqi_tuned', 'lqi_untuned', 'lqr_existing', 'zero']]
            results = list(pool.imap_unordered(envelope, jobs))
            (folder / 'envelope.json').write_text(json.dumps(results, indent=2))
            print('envelope done', flush=True)
        if 'training_baseline' in args.phases:
            from lqi.design import BREAKPOINTS
            from lqi import tune
            base = load_config()
            params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
            jobs = [(base, params, speed, [0., 0., 0., 0.], 4.) for speed in BREAKPOINTS]
            with Pool(args.workers, initializer=tune._init_worker) as tune_pool:
                outcomes = tune_pool.map(tune.evaluate, jobs)
            (folder / 'training_baseline.json').write_text(json.dumps(
                {f'{v:g}': {'cost': cost, 'cases': cases} for v, (cost, cases, _) in zip(BREAKPOINTS, outcomes)},
                indent=2))
            print('training baseline done', flush=True)
        if 'path' in args.phases:
            jobs = []
            for speed in PATH_SPEEDS:
                duration = 30. if speed <= 2. else 20. if speed <= 3. else 15.
                record = speed in PATH_RECORD_SPEEDS
                for name, kw in PATH_CASES:
                    jobs.append(('lqi_path', scenario(speed, duration=duration, pulse_start=2., name=name, **kw),
                                 record, {}))
                jobs.append(('lqi_tuned', scenario(speed, duration=duration, pulse_start=2., name='combined',
                                                   **dict(PATH_CASES)['combined']), record, {}))
            results = []
            for result, rows in pool.imap_unordered(evaluate, jobs):
                save_rows(folder, result, rows)
                results.append(result)
            (folder / 'path.json').write_text(json.dumps(results, indent=2))
            print('path done', flush=True)
    print('Saved', folder)


if __name__ == '__main__':
    main()
