"""Bench-only gravity-aided attitude estimator; quaternion x,y,z,w."""
import math
from .integration import OrientationIntegrator

G = 9.80665


def gravity_quaternion(accel):
    x, y, z = accel
    roll = math.atan2(y, z)
    pitch = math.atan2(-x, math.hypot(y, z))
    sr, cr = math.sin(roll / 2), math.cos(roll / 2)
    sp, cp = math.sin(pitch / 2), math.cos(pitch / 2)
    return (sr * cp, cr * sp, -sr * sp, cr * cp)


class AttitudeEstimator:
    def __init__(self, gain=1.0, max_dt=0.1, gravity_tolerance=0.15):
        if not all(math.isfinite(v) for v in (gain, max_dt, gravity_tolerance)) or gain < 0 or max_dt <= 0 or not 0 < gravity_tolerance < 1:
            raise ValueError('invalid estimator parameters')
        self.gain, self.max_dt, self.tolerance = gain, max_dt, gravity_tolerance
        self.integrator = OrientationIntegrator(max_dt)
        self.initialized = False
        self.last_time = None

    def update(self, gyro, accel, stamp):
        if len(gyro) != 3 or len(accel) != 3 or not all(math.isfinite(v) for v in (*gyro, *accel, stamp)):
            raise ValueError('non-finite IMU sample')
        norm = math.sqrt(sum(v*v for v in accel))
        trusted = abs(norm - G) <= self.tolerance * G
        if not self.initialized:
            if not trusted:
                return None, 'waiting_for_gravity'
            self.integrator.q = gravity_quaternion(accel)
            self.initialized = True
            self.last_time = stamp
            self.integrator.previous = (stamp, tuple(gyro))
            return self.integrator.q, 'initialized'
        dt = stamp - self.last_time
        if dt <= 0 or dt > self.max_dt:
            self.last_time = stamp
            self.integrator.previous = None
            return None, 'time_gap'
        self.last_time = stamp
        x, y, z, w = self.integrator.q
        # Predicted world-up vector in sensor axes (q maps sensor to world).
        predicted = (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y))
        if trusted:
            measured = tuple(v / norm for v in accel)
            # Rotation of measured gravity toward predicted gravity in body axes.
            correction = (measured[1]*predicted[2]-measured[2]*predicted[1],
                          measured[2]*predicted[0]-measured[0]*predicted[2],
                          measured[0]*predicted[1]-measured[1]*predicted[0])
            gyro = tuple(v + self.gain*c for v, c in zip(gyro, correction))
        q, skipped = self.integrator.update(gyro, stamp)
        return (None, 'time_gap') if skipped else (q, 'ok' if trusted else 'gyro_only')
