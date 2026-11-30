"""Design the gain-scheduled LQI look-up table from the paper plant.

Augmented state x = [phi - phi_ref, phi_dot, delta, e_int], input u = delta_dot,
e_int_dot = phi - phi_ref. Each velocity breakpoint is discretized with
zero-order hold at the controller period and solved with the discrete
algebraic Riccati equation. Gains are stored in the paper convention
u_raw = K(v) . x (i.e. K = -K_lqr).
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.linalg import expm, solve_discrete_are

from lqi.plant import continuous_model

ROOT = Path(__file__).resolve().parents[1]
BREAKPOINTS = [1.5 + i for i in range(12)]
# Bryson-rule scales: acceptable magnitudes of each state and of the input.
DEFAULT_SCALES = {'phi_rad': 0.0873, 'phi_dot_rad_s': 0.5, 'delta_rad': 0.1,
                  'e_int_rad_s': 0.05, 'u_rad_s': 5.0}


def augmented_model(params, speed):
    A3, B3 = continuous_model(params, speed)
    A = np.zeros((4, 4))
    A[:3, :3] = A3
    A[3, 0] = 1.
    B = np.vstack([B3, [[0.]]])
    return A, B


def discretize(A, B, dt):
    n, m = A.shape[0], B.shape[1]
    block = np.zeros((n + m, n + m))
    block[:n, :n] = A
    block[:n, n:] = B
    exponential = expm(block * dt)
    return exponential[:n, :n], exponential[:n, n:]


def weights(scales, multipliers=None):
    """Diagonal Q/R from Bryson scales and optional log10 multipliers."""
    multipliers = multipliers or {}
    q = [1. / scales[k]**2 * 10**multipliers.get(k, 0.)
         for k in ['phi_rad', 'phi_dot_rad_s', 'delta_rad', 'e_int_rad_s']]
    r = 1. / scales['u_rad_s']**2 * 10**multipliers.get('u_rad_s', 0.)
    return np.diag(q), np.array([[r]])


def lqi_gain(params, speed, dt, Q, R):
    Ad, Bd = discretize(*augmented_model(params, speed), dt)
    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    poles = np.linalg.eigvals(Ad - Bd @ K)
    return -K.ravel(), poles


def design_table(params, dt, scales=None, multipliers_by_speed=None, breakpoints=None):
    scales = scales or DEFAULT_SCALES
    breakpoints = breakpoints or BREAKPOINTS
    multipliers_by_speed = multipliers_by_speed or {}
    gains, spectral_radius = [], []
    for speed in breakpoints:
        Q, R = weights(scales, multipliers_by_speed.get(speed))
        K, poles = lqi_gain(params, speed, dt, Q, R)
        gains.append(K.tolist())
        spectral_radius.append(float(np.max(np.abs(poles))))
    return {'breakpoints_m_s': list(breakpoints), 'gains': gains,
            'design_spectral_radius': spectral_radius}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT / 'configs/lqi.json')
    args = parser.parse_args()
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    config = json.loads(args.output.read_text()) if args.output.exists() else {}
    dt = config.get('control_period_s', 0.01)
    table = design_table(params, dt, config.get('bryson_scales'),
                         {float(k): v for k, v in config.get('weight_multipliers', {}).items()})
    config.update(table)
    config.setdefault('control_period_s', dt)
    config.setdefault('bryson_scales', DEFAULT_SCALES)
    args.output.write_text(json.dumps(config, indent=2) + '\n')
    for speed, gain, radius in zip(table['breakpoints_m_s'], table['gains'],
                                   table['design_spectral_radius']):
        print(f'{speed:5.1f} m/s  K={np.round(gain, 3)}  |pole|max={radius:.4f}')


if __name__ == '__main__':
    main()
