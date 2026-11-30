"""Unit checks for the gain-scheduled LQI: no simulator needed.

Run: .venv/bin/python tests/check_lqi_controller.py
"""
import json
import math
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lqi.controller import GainScheduledLQI, load_config
from lqi.design import augmented_model, design_table, discretize
from lqi.plant import continuous_model, nonlinear_roll_acceleration


def obs(t, roll=0., rate=0., steer=0., speed=4., y=0., yaw=0.):
    return SimpleNamespace(time_s=t, roll_rad=roll, roll_rate_rad_s=rate, steer_rad=steer,
                           forward_speed_m_s=speed, y_m=y, yaw_rad=yaw)


def main():
    config = dict(load_config(), path_hold={'enabled': False})
    params = json.loads((ROOT / 'configs/lqi_plant.json').read_text())
    controller = GainScheduledLQI(config)
    table = np.asarray(config['gains'])
    bp = config['breakpoints_m_s']

    # (2) Lerp: exact at breakpoints, linear between, held outside the table.
    for speed, row in zip(bp, table):
        assert np.allclose(controller.gain(speed), row)
    assert np.allclose(controller.gain((bp[0] + bp[1]) / 2), (table[0] + table[1]) / 2)
    assert np.allclose(controller.gain(0.), table[0]) and np.allclose(controller.gain(99.), table[-1])

    # (4) Integral clamp and crash reset.
    c = dict(config, gains=np.zeros_like(table).tolist())
    lqi = GainScheduledLQI(c)
    t = 0.
    for _ in range(100000):
        lqi.update(obs(t, roll=0.5))
        t += c['control_period_s']
    assert math.isclose(lqi.e_int, c['integral_limit'])
    lqi.update(obs(t, roll=c['phi_crash_rad'] + .01))
    assert lqi.e_int == 0.

    # (5)-(6) Rate saturation, sign mapping and position-target integration.
    huge = dict(config, gains=[[1e6, 0, 0, 0]] * len(bp))
    lqi = GainScheduledLQI(huge)
    lqi.update(obs(0., roll=.01))
    assert math.isclose(abs(lqi.latest['lqi_u_cmd_rad_s']), huge['u_max_rad_s'])
    assert math.isclose(lqi.rate_command, huge['steer_sign'] * huge['u_max_rad_s'])
    target = lqi.update(obs(.001, roll=.01))
    assert math.isclose(target, lqi.rate_command * .001, rel_tol=1e-9)
    # Servo leash keeps the integrated target near the measured angle.
    for k in range(2, 200):
        target = lqi.update(obs(k * .001, roll=.01))
    assert abs(target) <= huge['servo_leash_rad'] + 1e-12

    # Reset on time going backwards (runner restart).
    lqi.update(obs(0., roll=.01))
    assert lqi.e_int <= .01 * huge['control_period_s'] + 1e-12

    # Linearization matches the nonlinear paper equation for small signals.
    for speed in [1.5, 6.5, 12.5]:
        A, B = continuous_model(params, speed)
        x, u = np.array([1e-4, 0., 2e-4]), 3e-4
        linear = (A @ x + B[:, 0] * u)[1]
        assert math.isclose(linear, nonlinear_roll_acceleration(params, x[0], x[2], u, speed), rel_tol=1e-3)

    # Design: the closed loop of the paper model is stable at every breakpoint.
    design = design_table(params, config['control_period_s'], config['bryson_scales'])
    assert max(design['design_spectral_radius']) < 1.
    for speed, gain in zip(design['breakpoints_m_s'], design['gains']):
        Ad, Bd = discretize(*augmented_model(params, speed), config['control_period_s'])
        assert np.max(np.abs(np.linalg.eigvals(Ad + Bd @ np.asarray(gain)[None, :]))) < 1.
    # Straight-line hold: left of the line (y > 0) asks for a right lean (positive
    # simulator roll); heading left adds to it; the reference is clipped per speed.
    path = load_config()
    p = path['path_hold']
    assert p['enabled']
    lqi = GainScheduledLQI(path)
    lqi.update(obs(0., speed=8., y=.5))
    omega = np.interp(8., p['speeds_m_s'], p['omega_rad_s'])
    assert math.isclose(lqi.phi_ref, omega**2 * .5 / 9.81, rel_tol=1e-9) and lqi.phi_ref > 0
    lqi = GainScheduledLQI(path)
    lqi.update(obs(0., speed=8., yaw=.05))
    assert lqi.phi_ref > 0
    lqi = GainScheduledLQI(path)
    lqi.update(obs(0., speed=8., y=-50.))
    assert math.isclose(lqi.phi_ref, -np.interp(8., p['speeds_m_s'], p['phi_ref_limit_rad']))
    print('LQI controller checks passed.')


if __name__ == '__main__':
    main()
