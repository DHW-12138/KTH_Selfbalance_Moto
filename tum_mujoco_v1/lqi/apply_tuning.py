"""Write tuned weight multipliers into configs/lqi.json and regenerate K(v).

Gains are always re-derived from the paper plant with the tuned weights, so
the stored table stays a pure LQI design. --smooth applies a 3-point moving
average to the log10 multipliers across neighbouring breakpoints.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from lqi.design import design_table
from lqi.tune import KEYS

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    runs = sorted((ROOT / 'results/lqi_tuning').glob('2*'))
    parser.add_argument('--run', type=Path, default=runs[-1] if runs else None)
    parser.add_argument('--smooth', action='store_true')
    parser.add_argument('--config', type=Path, default=ROOT / 'configs/lqi.json')
    args = parser.parse_args()
    files = sorted(args.run.glob('v*.json'), key=lambda f: float(f.stem[1:]))
    speeds = [float(f.stem[1:]) for f in files]
    values = np.array([json.loads(f.read_text())['multipliers'] for f in files])
    if args.smooth and len(values) > 2:
        padded = np.vstack([values[:1], values, values[-1:]])
        values = (padded[:-2] + padded[1:-1] + padded[2:]) / 3
    config = json.loads(args.config.read_text())
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    multipliers = {speed: dict(zip(KEYS, map(float, row))) for speed, row in zip(speeds, values)}
    missing = [v for v in config['breakpoints_m_s'] if v not in multipliers]
    if missing:
        raise SystemExit(f'Tuning run lacks breakpoints {missing}; finish tuning first.')
    config.update(design_table(params, config['control_period_s'], config['bryson_scales'], multipliers,
                               config['breakpoints_m_s']))
    config['weight_multipliers'] = {f'{v:g}': m for v, m in multipliers.items()}
    config['tuning_run'] = str(args.run.resolve().relative_to(ROOT))
    config['tuning_smoothed'] = bool(args.smooth)
    args.config.write_text(json.dumps(config, indent=2) + '\n')
    for speed, gain in zip(config['breakpoints_m_s'], config['gains']):
        print(f'{speed:5.1f} m/s  K={np.round(gain, 3)}')


if __name__ == '__main__':
    main()
