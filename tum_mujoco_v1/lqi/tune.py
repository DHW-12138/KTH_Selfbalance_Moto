"""Tune LQI weights per velocity breakpoint with CMA-ES on the nonlinear model.

Search variables are log10 multipliers of the Bryson weights for phi_dot,
delta, e_int and u (phi is the fixed reference). Every candidate gain is
designed on the paper plant, then scored in closed loop on the unchanged
MuJoCo model. The simulator is left-right symmetric, so one side per
scenario is simulated; mirrored cases are covered by validation.
"""
import argparse
import json
import time
from datetime import datetime
from multiprocessing import Pool
from pathlib import Path

import cma
import numpy as np

from lqi.controller import GainScheduledLQI, load_config
from lqi.design import BREAKPOINTS, lqi_gain, weights
from lqi.simulate import scenario, run

ROOT = Path(__file__).resolve().parents[1]
KEYS = ['phi_dot_rad_s', 'delta_rad', 'e_int_rad_s', 'u_rad_s']
_ENV = None


def training_cases(speed, duration=4.):
    return [scenario(speed, roll_deg=2., duration=duration, name='roll2'),
            scenario(speed, roll_deg=5., duration=duration, name='roll5'),
            scenario(speed, pulse_Nm=20., pulse_start=.5, duration=duration, name='pulse20'),
            scenario(speed, phi_ref_deg=3., phi_ref_time=.5, duration=duration, name='ref3')]


def case_cost(m, duration):
    if m['status'] == 'fall':
        return 100. + 20. * (1. - m['duration_s'] / duration)
    settle = m['settling_s'] if m['recovered'] else 4. + 10. * abs(m['final_roll_error_deg'])
    return (100. * m['iae_roll_rad_s'] + settle + 3. * m['torque_saturation_fraction']
            + m['rate_saturation_fraction'] + .02 * m['rate_command_variation_rad_s'])


def single_speed_config(base, params, speed, multipliers):
    Q, R = weights(base['bryson_scales'], dict(zip(KEYS, multipliers)))
    gain, poles = lqi_gain(params, speed, base['control_period_s'], Q, R)
    # Inner balance loop only: the straight-line outer loop is tuned separately.
    config = dict(base, breakpoints_m_s=[speed - .5, speed + .5], gains=[gain.tolist()] * 2,
                  path_hold={'enabled': False})
    return config, float(np.max(np.abs(poles)))


def _init_worker(torque_limit=None):
    global _ENV
    from balance_env import BalanceEnv
    limit = torque_limit or load_config().get('servo_torque_limit_Nm', 10.)
    _ENV = BalanceEnv(speed=4., torque_limit_Nm=limit)


def evaluate(job):
    base, params, speed, multipliers, duration = job
    config, radius = single_speed_config(base, params, speed, multipliers)
    results = []
    for case in training_cases(speed, duration):
        try:
            metrics, _ = run(_ENV, GainScheduledLQI(config), case)
        except RuntimeError as error:  # numerical failure counts as a fall
            metrics = {'name': case['name'], 'status': 'fall', 'duration_s': 0., 'error': str(error)}
        metrics['cost'] = case_cost(metrics, duration)
        results.append(metrics)
    return float(sum(r['cost'] for r in results)), results, radius


def tune_speed(pool, base, params, speed, x0, sigma, iterations, popsize, duration, seed):
    es = cma.CMAEvolutionStrategy(list(x0), sigma, {'bounds': [-3, 3], 'popsize': popsize,
                                                    'maxiter': iterations, 'seed': seed, 'verbose': -9})
    history, best = [], None
    jobs = [(base, params, speed, list(x0), duration)]
    start_cost, start_cases, _ = pool.map(evaluate, jobs)[0]
    best = {'cost': start_cost, 'multipliers': list(x0), 'cases': start_cases, 'generation': 0}
    while not es.stop():
        candidates = es.ask()
        outcomes = pool.map(evaluate, [(base, params, speed, list(x), duration) for x in candidates])
        costs = [o[0] for o in outcomes]
        es.tell(candidates, costs)
        index = int(np.argmin(costs))
        if costs[index] < best['cost']:
            best = {'cost': costs[index], 'multipliers': list(map(float, candidates[index])),
                    'cases': outcomes[index][1], 'generation': es.countiter}
        history.append({'generation': es.countiter, 'best_cost': best['cost'],
                        'generation_min': float(min(costs)), 'generation_median': float(np.median(costs))})
        print(f'  v={speed:g} gen {es.countiter}: min {min(costs):.3f} best {best["cost"]:.3f}', flush=True)
    return best, start_cost, history


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speeds', type=float, nargs='*', default=None)
    parser.add_argument('--iterations', type=int, default=12)
    parser.add_argument('--warm-iterations', type=int, default=8,
                        help='Generations for speeds warm-started from a tuned neighbour.')
    parser.add_argument('--warm-sigma', type=float, default=.4)
    parser.add_argument('--popsize', type=int, default=8)
    parser.add_argument('--sigma', type=float, default=.7)
    parser.add_argument('--duration', type=float, default=4.)
    parser.add_argument('--workers', type=int, default=4)
    parser.add_argument('--seed', type=int, default=1)
    parser.add_argument('--x0', type=float, nargs=4, default=[0., 0., 0., 1.4])
    args = parser.parse_args()
    base = load_config()
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    speeds = args.speeds or BREAKPOINTS
    output = ROOT / 'results/lqi_tuning' / datetime.now().strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True)
    (output / 'config.json').write_text(json.dumps({**vars(args), 'speeds': speeds,
                                                    'keys': KEYS, 'base_config': base}, indent=2))
    # Warm-start outward from the middle of the range.
    middle = min(speeds, key=lambda v: abs(v - 4.5))
    order = [v for v in sorted(speeds) if v >= middle] + [v for v in sorted(speeds, reverse=True) if v < middle]
    results = {}
    with Pool(args.workers, initializer=_init_worker) as pool:
        for speed in order:
            neighbours = [v for v in results if abs(v - speed) <= 1.0 + 1e-9]
            x0 = results[min(neighbours, key=lambda v: abs(v - speed))]['multipliers'] if neighbours else args.x0
            sigma, iterations = (args.warm_sigma, args.warm_iterations) if neighbours else (args.sigma, args.iterations)
            began = time.time()
            best, start_cost, history = tune_speed(pool, base, params, speed, x0, sigma,
                                                   iterations, args.popsize, args.duration, args.seed)
            best.update(start_cost=start_cost, x0=list(x0), history=history, wall_s=time.time() - began)
            results[speed] = best
            (output / f'v{speed:g}.json').write_text(json.dumps(best, indent=2))
            print(f'v={speed:g} done: cost {start_cost:.3f} -> {best["cost"]:.3f}, '
                  f'multipliers {np.round(best["multipliers"], 3)}', flush=True)
    summary = {f'{v:g}': {'multipliers': dict(zip(KEYS, results[v]['multipliers'])), 'cost': results[v]['cost'],
                          'start_cost': results[v]['start_cost'],
                          'all_recovered': all(c.get('recovered') for c in results[v]['cases'])}
               for v in sorted(results)}
    (output / 'summary.json').write_text(json.dumps(summary, indent=2))
    print('Saved', output)


if __name__ == '__main__':
    main()
