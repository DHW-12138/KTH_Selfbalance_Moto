import math
import pytest
from iim42652_gyro.attitude import AttitudeEstimator, G
from iim42652_gyro.integration import quaternion_to_rpy


def test_initial_tilt_and_correction():
    e = AttitudeEstimator(gain=2)
    angle = 0.3
    a = (0, G*math.sin(angle), G*math.cos(angle))
    q, status = e.update((0, 0, 0), a, 1.)
    assert status == 'initialized'
    assert quaternion_to_rpy(q)[0] == pytest.approx(angle)
    for i in range(1, 501):
        q, _ = e.update((0.02, 0, 0), a, 1 + i * .01)
    assert abs(quaternion_to_rpy(q)[0] - angle) < .02


def test_rotation_and_gravity_rejection():
    e = AttitudeEstimator(gain=0)
    e.update((0, 0, 1), (0, 0, G), 1)
    for i in range(1, 101):
        q, status = e.update((0, 0, 1), (0, 0, 2*G), 1 + .01*i)
    assert status == 'gyro_only'
    assert quaternion_to_rpy(q)[2] == pytest.approx(1, abs=1e-5)


def test_invalid_and_time_gap():
    e = AttitudeEstimator()
    assert e.update((0, 0, 0), (0, 0, 0), 1)[1] == 'waiting_for_gravity'
    e.update((0, 0, 0), (0, 0, G), 1)
    assert e.update((0, 0, 0), (0, 0, G), 2)[1] == 'time_gap'
    with pytest.raises(ValueError):
        e.update((float('nan'), 0, 0), (0, 0, G), 2.01)
