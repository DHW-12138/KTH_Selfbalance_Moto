"""Three-axis one-pole low-pass filter, independent of ROS and hardware."""
import math


class GyroLowPass:
    def __init__(self, enabled=True, cutoff_hz=10.0, odr_hz=100.0, max_dt=0.1):
        if not isinstance(enabled, bool):
            raise ValueError('gyro_filter_enabled must be boolean')
        if not math.isfinite(odr_hz) or odr_hz <= 0:
            raise ValueError('odr_hz must be positive and finite')
        if not math.isfinite(cutoff_hz) or cutoff_hz <= 0:
            raise ValueError('gyro_filter_cutoff_hz must be positive and finite')
        if enabled and cutoff_hz >= odr_hz / 2:
            raise ValueError('gyro_filter_cutoff_hz must be below half of odr_hz')
        if not math.isfinite(max_dt) or max_dt <= 0:
            raise ValueError('Filter max_dt must be positive and finite')
        self.enabled = enabled
        self.cutoff_hz = cutoff_hz
        self.max_dt = max_dt
        self.reset()

    def reset(self):
        self.value = None
        self.previous_time = None

    def update(self, velocity, now):
        velocity = tuple(velocity)
        if len(velocity) != 3 or not all(math.isfinite(v) for v in velocity):
            raise ValueError('Filter input must contain three finite angular velocities')
        if not math.isfinite(now):
            raise ValueError('Filter timestamp must be finite')
        dt = None if self.previous_time is None else now - self.previous_time
        # Initialize from the measurement, not zero. Discard stale filter history
        # after an outage or clock discontinuity rather than inventing missing motion.
        if (not self.enabled or self.value is None or dt <= 0 or dt > self.max_dt):
            result = velocity
        else:
            alpha = -math.expm1(-2 * math.pi * self.cutoff_hz * dt)
            result = tuple(y + alpha * (x - y) for x, y in zip(velocity, self.value))
        self.value = result
        self.previous_time = now
        return result
