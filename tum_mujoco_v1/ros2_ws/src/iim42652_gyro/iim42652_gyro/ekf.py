"""Quaternion error-state EKF using gyroscope and gravity direction.

The nominal state is orientation (sensor frame to initial world frame) plus a
three-axis gyroscope bias. The six-dimensional error state is
``[delta_angle, delta_bias]`` in the sensor/body frame.
"""
import math

import numpy as np


G = 9.80665


def _skew(vector):
    x, y, z = vector
    return np.array(((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0)))


def _multiply(left, right):
    ax, ay, az, aw = left
    bx, by, bz, bw = right
    return np.array((aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw,
                     aw * bw - ax * bx - ay * by - az * bz))


def _rotation_vector_quaternion(vector):
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return np.array((0.5 * vector[0], 0.5 * vector[1],
                         0.5 * vector[2], 1.0))
    scale = math.sin(angle / 2.0) / angle
    return np.array((vector[0] * scale, vector[1] * scale,
                     vector[2] * scale, math.cos(angle / 2.0)))


def _normalize_quaternion(quaternion):
    norm = float(np.linalg.norm(quaternion))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError('EKF quaternion is invalid')
    result = np.asarray(quaternion, dtype=float) / norm
    # q and -q are equivalent. A stable hemisphere avoids output sign jumps.
    return -result if result[3] < 0.0 else result


def _gravity_quaternion(acceleration):
    x, y, z = acceleration
    roll = math.atan2(y, z)
    pitch = math.atan2(-x, math.hypot(y, z))
    sr, cr = math.sin(roll / 2.0), math.cos(roll / 2.0)
    sp, cp = math.sin(pitch / 2.0), math.cos(pitch / 2.0)
    return np.array((sr * cp, cr * sp, -sr * sp, cr * cp))


class AttitudeErrorStateEkf:
    """Six-error-state attitude and gyro-bias EKF.

    Gravity observes tilt only. Yaw and yaw-axis bias remain unobservable
    without a magnetometer or another absolute heading measurement.
    """

    def __init__(self, *, max_dt=0.1, gravity_tolerance=0.15,
                 gyro_noise_std=0.01, bias_random_walk_std=0.0005,
                 accel_direction_std=0.05, initial_tilt_std=0.0872665,
                 initial_yaw_std=3.14159, initial_bias_std=0.02,
                 max_abs_bias=0.2):
        values = (max_dt, gravity_tolerance, gyro_noise_std,
                  bias_random_walk_std, accel_direction_std,
                  initial_tilt_std, initial_yaw_std, initial_bias_std,
                  max_abs_bias)
        if (not all(math.isfinite(float(value)) for value in values)
                or max_dt <= 0.0 or not 0.0 < gravity_tolerance < 1.0
                or min(gyro_noise_std, bias_random_walk_std,
                       accel_direction_std, initial_tilt_std,
                       initial_yaw_std, initial_bias_std, max_abs_bias) <= 0.0):
            raise ValueError('Invalid EKF noise, covariance, or limit parameter')
        self.max_dt = float(max_dt)
        self.gravity_tolerance = float(gravity_tolerance)
        self.gyro_noise_std = float(gyro_noise_std)
        self.bias_random_walk_std = float(bias_random_walk_std)
        self.accel_direction_std = float(accel_direction_std)
        self.initial_variances = np.square((initial_tilt_std, initial_tilt_std,
                                            initial_yaw_std, initial_bias_std,
                                            initial_bias_std, initial_bias_std))
        self.max_abs_bias = float(max_abs_bias)
        self.reset()

    def reset(self):
        self.quaternion = np.array((0.0, 0.0, 0.0, 1.0))
        self.bias = np.zeros(3)
        self.covariance = np.diag(self.initial_variances)
        self.last_time = None
        self.initialized = False

    def _predicted_gravity(self):
        x, y, z, w = self.quaternion
        return np.array((2.0 * (x * z - w * y),
                         2.0 * (y * z + w * x),
                         1.0 - 2.0 * (x * x + y * y)))

    def _predict(self, gyro, dt):
        omega = gyro - self.bias
        self.quaternion = _normalize_quaternion(
            _multiply(self.quaternion, _rotation_vector_quaternion(omega * dt)))
        continuous = np.zeros((6, 6))
        continuous[:3, :3] = -_skew(omega)
        continuous[:3, 3:] = -np.eye(3)
        transition = np.eye(6) + continuous * dt
        noise = np.diag([self.gyro_noise_std ** 2] * 3
                        + [self.bias_random_walk_std ** 2] * 3) * dt
        self.covariance = transition @ self.covariance @ transition.T + noise

    def _correct_gravity(self, measured_direction):
        predicted = self._predicted_gravity()
        observation = np.zeros((3, 6))
        observation[:, :3] = _skew(predicted)
        measurement_covariance = np.eye(3) * self.accel_direction_std ** 2
        innovation = measured_direction - predicted
        innovation_covariance = (observation @ self.covariance
                                 @ observation.T + measurement_covariance)
        cross_covariance = self.covariance @ observation.T
        try:
            gain = np.linalg.solve(innovation_covariance,
                                   cross_covariance.T).T
        except np.linalg.LinAlgError as exc:
            raise ValueError('EKF innovation covariance is singular') from exc
        correction = gain @ innovation
        self.quaternion = _normalize_quaternion(
            _multiply(self.quaternion,
                      _rotation_vector_quaternion(correction[:3])))
        self.bias = np.clip(self.bias + correction[3:],
                            -self.max_abs_bias, self.max_abs_bias)
        identity = np.eye(6)
        residual_transition = identity - gain @ observation
        # Joseph form preserves symmetry and positive semidefiniteness.
        self.covariance = (residual_transition @ self.covariance
                           @ residual_transition.T
                           + gain @ measurement_covariance @ gain.T)
        # The estimated small-angle error was injected into the nominal
        # quaternion; express the remaining covariance around the new nominal.
        reset_jacobian = np.eye(6)
        reset_jacobian[:3, :3] -= 0.5 * _skew(correction[:3])
        self.covariance = (reset_jacobian @ self.covariance
                           @ reset_jacobian.T)
        self.covariance = 0.5 * (self.covariance + self.covariance.T)

    def update(self, gyro, acceleration, stamp):
        gyro = np.asarray(gyro, dtype=float)
        acceleration = np.asarray(acceleration, dtype=float)
        if (gyro.shape != (3,) or acceleration.shape != (3,)
                or not np.all(np.isfinite(gyro))
                or not np.all(np.isfinite(acceleration))
                or not math.isfinite(float(stamp))):
            raise ValueError('EKF input sample must be finite three-axis data')
        acceleration_norm = float(np.linalg.norm(acceleration))
        gravity_trusted = abs(acceleration_norm - G) <= self.gravity_tolerance * G
        if not self.initialized:
            if not gravity_trusted or acceleration_norm < 1e-9:
                return None, 'waiting_for_gravity'
            self.quaternion = _normalize_quaternion(
                _gravity_quaternion(acceleration))
            self.last_time = float(stamp)
            self.initialized = True
            return self.quaternion.copy(), 'initialized'
        dt = float(stamp) - self.last_time
        self.last_time = float(stamp)
        if dt <= 0.0 or dt > self.max_dt:
            return None, 'time_gap'
        self._predict(gyro, dt)
        if gravity_trusted and acceleration_norm > 1e-9:
            self._correct_gravity(acceleration / acceleration_norm)
            status = 'ok'
        else:
            status = 'gyro_only'
        if (not np.all(np.isfinite(self.quaternion))
                or not np.all(np.isfinite(self.bias))
                or not np.all(np.isfinite(self.covariance))):
            self.reset()
            raise ValueError('EKF state became non-finite')
        return self.quaternion.copy(), status

    @property
    def orientation_covariance(self):
        return self.covariance[:3, :3].copy()
