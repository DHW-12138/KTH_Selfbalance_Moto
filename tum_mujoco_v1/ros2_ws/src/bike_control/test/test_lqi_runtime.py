import json
import math
from pathlib import Path

import pytest

from bike_control.lqi_runtime import BalanceLQI


def controller():
    config = json.loads((Path(__file__).parents[1] / 'config' /
                         'lqi_simulation_source.json').read_text())
    config['path_hold']['enabled'] = False
    return BalanceLQI(config)


def test_finite_command_and_limits():
    lqi = controller()
    command = lqi.step(0.02, 0.0, 0.0, 4.0, 0.01)
    assert math.isfinite(command)
    assert abs(command) <= lqi.config['steer_limit_rad']
    assert abs(command) <= lqi.config['servo_leash_rad']


@pytest.mark.parametrize('value', [float('nan'), float('inf'), -float('inf')])
def test_nonfinite_inputs_fail_closed(value):
    lqi = controller()
    with pytest.raises(ValueError):
        lqi.step(value, 0.0, 0.0, 4.0, 0.01)


def test_invalid_control_gap_resets():
    lqi = controller()
    lqi.step(0.02, 0.0, 0.0, 4.0, 0.01)
    with pytest.raises(ValueError):
        lqi.step(0.02, 0.0, 0.0, 4.0, 0.2)
    assert lqi.integral == 0.0
