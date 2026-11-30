import math

import numpy as np
import pytest

from iim42652_gyro.ekf import AttitudeErrorStateEkf, G
from iim42652_gyro.integration import quaternion_to_rpy


def test_initializes_roll_and_pitch_from_gravity():
    ekf = AttitudeErrorStateEkf()
    roll = 0.25
    acceleration = (0.0, G * math.sin(roll), G * math.cos(roll))
    quaternion, status = ekf.update((0.0, 0.0, 0.0), acceleration, 1.0)
    assert status == 'initialized'
    assert quaternion_to_rpy(quaternion)[0] == pytest.approx(roll)


def test_estimates_residual_roll_axis_gyro_bias():
    ekf = AttitudeErrorStateEkf(accel_direction_std=0.03)
    ekf.update((0.1, 0.0, 0.0), (0.0, 0.0, G), 0.0)
    for index in range(1, 1501):
        quaternion, status = ekf.update(
            (0.1, 0.0, 0.0), (0.0, 0.0, G), index * 0.01)
    assert status == 'ok'
    assert abs(quaternion_to_rpy(quaternion)[0]) < 0.01
    assert ekf.bias[0] == pytest.approx(0.1, abs=0.01)


def test_rejects_non_gravity_acceleration_and_integrates_yaw():
    ekf = AttitudeErrorStateEkf()
    ekf.update((0.0, 0.0, 1.0), (0.0, 0.0, G), 0.0)
    for index in range(1, 101):
        quaternion, status = ekf.update(
            (0.0, 0.0, 1.0), (0.0, 0.0, 2.0 * G), index * 0.01)
    assert status == 'gyro_only'
    assert quaternion_to_rpy(quaternion)[2] == pytest.approx(1.0, abs=1e-5)


def test_covariance_stays_symmetric_positive_and_time_gaps_are_skipped():
    ekf = AttitudeErrorStateEkf()
    ekf.update((0.0, 0.0, 0.0), (0.0, 0.0, G), 1.0)
    assert ekf.update((0.0, 0.0, 0.0), (0.0, 0.0, G), 2.0)[1] == 'time_gap'
    quaternion, _ = ekf.update((0.0, 0.0, 0.0), (0.0, 0.0, G), 2.01)
    assert quaternion is not None
    assert np.allclose(ekf.covariance, ekf.covariance.T)
    assert np.linalg.eigvalsh(ekf.covariance).min() >= -1e-12


def test_invalid_input_and_reset():
    ekf = AttitudeErrorStateEkf()
    assert ekf.update((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0)[1] == 'waiting_for_gravity'
    with pytest.raises(ValueError):
        ekf.update((float('nan'), 0.0, 0.0), (0.0, 0.0, G), 1.0)
    ekf.update((0.0, 0.0, 0.0), (0.0, 0.0, G), 1.0)
    ekf.reset()
    assert not ekf.initialized
    assert np.allclose(ekf.bias, 0.0)
