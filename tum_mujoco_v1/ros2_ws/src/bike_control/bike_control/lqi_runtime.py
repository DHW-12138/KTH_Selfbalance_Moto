"""Small, ROS-independent runtime subset of the validated simulation LQI."""
import bisect
import math


class BalanceLQI:
    def __init__(self, config):
        self.config = dict(config)
        self.breakpoints = [float(v) for v in config['breakpoints_m_s']]
        self.gains = [[float(k) for k in row] for row in config['gains']]
        if (len(self.breakpoints) != len(self.gains)
                or any(len(row) != 4 for row in self.gains)
                or any(b <= a for a, b in zip(self.breakpoints, self.breakpoints[1:]))):
            raise ValueError('LQI gain table must be finite N x 4 with increasing speeds')
        if not all(math.isfinite(k) for row in self.gains for k in row):
            raise ValueError('LQI gain table contains non-finite values')
        self.reset()

    def reset(self, steering_position=0.0):
        self.integral = 0.0
        self.angle_command = float(steering_position)
        self.latest = {}

    @staticmethod
    def _interpolate(value, points, values):
        if value <= points[0]: return values[0]
        if value >= points[-1]: return values[-1]
        index = bisect.bisect_right(points, value) - 1
        fraction = (value - points[index]) / (points[index + 1] - points[index])
        return values[index] + fraction * (values[index + 1] - values[index])

    def gain(self, speed):
        return [self._interpolate(speed, self.breakpoints, [row[j] for row in self.gains])
                for j in range(4)]

    def step(self, roll, roll_rate, steering_position, speed, dt):
        values = (roll, roll_rate, steering_position, speed, dt)
        if not all(math.isfinite(float(value)) for value in values):
            raise ValueError('LQI input is not finite')
        if dt <= 0 or dt > 0.05:
            self.reset(steering_position)
            raise ValueError('LQI control interval is outside (0, 0.05] s')
        c = self.config
        if abs(roll) >= float(c['phi_crash_rad']):
            self.integral = 0.0
        else:
            limit = float(c['integral_limit'])
            self.integral = min(max(self.integral + roll * dt, -limit), limit)
        sign = float(c['steer_sign'])
        state = (roll, roll_rate, sign * steering_position, self.integral)
        gain = self.gain(speed)
        raw_rate = sum(k * x for k, x in zip(gain, state))
        rate_limit = float(c['u_max_rad_s'])
        paper_rate = min(max(raw_rate, -rate_limit), rate_limit)
        joint_rate = sign * paper_rate
        self.angle_command += joint_rate * dt
        leash = float(c['servo_leash_rad'])
        self.angle_command = min(max(self.angle_command, steering_position - leash),
                                 steering_position + leash)
        angle_limit = float(c['steer_limit_rad'])
        self.angle_command = min(max(self.angle_command, -angle_limit), angle_limit)
        if not math.isfinite(self.angle_command):
            self.reset(steering_position)
            raise ValueError('LQI produced a non-finite steering target')
        self.latest = dict(raw_rate=raw_rate, limited_rate=paper_rate,
                           integral=self.integral, command=self.angle_command)
        return self.angle_command
