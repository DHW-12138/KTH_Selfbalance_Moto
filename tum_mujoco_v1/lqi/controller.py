"""Runtime gain-scheduled LQI for the position-controlled steering servo.

Implements equations (1)-(6) of the paper: velocity-interpolated gains K(v),
integral state with clamp and crash reset, and a steering-rate command
limited to u_max. The rate command is integrated into a steering-angle target
because the real servo accepts position commands; use --input-mode angle.

The outer LQI loop runs every control_period_s; between updates the position
target ramps at the held rate, so the servo sees a smooth reference.

Optional straight-line hold (config 'path_hold') supplies phi_ref, the paper's
reference input. In a coordinated turn the lateral acceleration is about g*phi
for any speed, so a PD on the lateral error to the x-axis line gives
phi_ref = (omega^2*e_y + 2*zeta*omega*v*sin(e_yaw))/g, limited per speed.
Positive simulator roll leans right (-y), hence the positive sign.
Angles are radians and rates radians/second in both the simulator and paper
frames; steer_sign maps the simulator steering joint to the paper delta.
Pure Python (no numpy) so the ROS controller node can import it directly.
"""
import bisect
import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Extra CSV columns written by run_balance.py when this controller is loaded.
TELEMETRY_FIELDS = ['lqi_speed_m_s', 'lqi_phi_ref_rad', 'lqi_e_int', 'lqi_u_raw_rad_s',
                    'lqi_u_cmd_rad_s', 'lqi_rate_saturated', 'lqi_angle_command_rad',
                    'lqi_K0', 'lqi_K1', 'lqi_K2', 'lqi_K3',
                    'lqi_lateral_error_m', 'lqi_heading_error_rad']
GRAVITY = 9.81


def load_config(path=None):
    return json.loads(Path(path or ROOT / 'configs/lqi.json').read_text())


class GainScheduledLQI:
    def __init__(self, config=None):
        self.config = dict(config or load_config())
        c = self.config
        self.breakpoints = [float(v) for v in c['breakpoints_m_s']]
        self.gains = [[float(k) for k in row] for row in c['gains']]
        if (len(self.gains) != len(self.breakpoints) or any(len(row) != 4 for row in self.gains)
                or any(b <= a for a, b in zip(self.breakpoints, self.breakpoints[1:]))):
            raise ValueError('Gain table must be N x 4 with increasing breakpoints.')
        if not all(math.isfinite(k) for row in self.gains for k in row):
            raise ValueError('Gain table must be finite.')
        for key in ['control_period_s', 'u_max_rad_s', 'integral_limit', 'phi_crash_rad',
                    'steer_limit_rad', 'servo_leash_rad']:
            if not math.isfinite(c[key]) or c[key] <= 0:
                raise ValueError(f'{key} must be finite and positive.')
        if c['steer_sign'] not in (-1., 1.):
            raise ValueError('steer_sign must be +1 or -1.')
        self.phi_ref = float(c.get('phi_ref_rad', 0.))
        self.reset()

    def reset(self):
        self.e_int = 0.
        self.rate_command = 0.
        self.angle_command = None
        self.last_time = None
        self.next_update = None
        self.latest = {}
        self.latest_path = {}

    def gain(self, speed):
        """Linear interpolation with end-point hold, K(v) = Lerp(v, V_bp, K_lut)."""
        bp = self.breakpoints
        return [self._lerp(speed, bp, [row[j] for row in self.gains]) for j in range(4)]

    @staticmethod
    def _lerp(speed, breakpoints, values):
        if speed <= breakpoints[0]:
            return values[0]
        if speed >= breakpoints[-1]:
            return values[-1]
        i = bisect.bisect_right(breakpoints, speed) - 1
        return values[i] + (values[i + 1] - values[i]) * (speed - breakpoints[i]) / (breakpoints[i + 1] - breakpoints[i])

    def _path_reference(self, obs, speed):
        """Roll reference that steers back onto the line y = y_ref, heading yaw_ref.

        omega, zeta and the phi_ref limit are interpolated over speeds_m_s: the
        outer loop must stay well below the (slow, low-speed) roll-loop bandwidth.
        """
        p = self.config['path_hold']
        lateral = float(obs.y_m) - p.get('y_ref_m', 0.)
        heading = math.remainder(float(obs.yaw_rad) - p.get('yaw_ref_rad', 0.), 2 * math.pi)
        omega, zeta, limit = (self._lerp(speed, p['speeds_m_s'], p[key])
                              for key in ('omega_rad_s', 'zeta', 'phi_ref_limit_rad'))
        reference = (omega**2 * lateral + 2 * zeta * omega * speed * math.sin(heading)) / GRAVITY
        self.phi_ref = min(max(reference, -limit), limit)
        self.latest_path = {'lqi_lateral_error_m': lateral, 'lqi_heading_error_rad': heading}

    def _outer_update(self, obs):
        c = self.config
        sign = c['steer_sign']
        phi = float(obs.roll_rad)
        self.latest_path = {}
        if (c.get('path_hold') or {}).get('enabled'):
            self._path_reference(obs, float(obs.forward_speed_m_s))
        error = phi - self.phi_ref
        if abs(phi) < c['phi_crash_rad']:
            self.e_int = min(max(self.e_int + error * c['control_period_s'],
                                 -c['integral_limit']), c['integral_limit'])
        else:
            self.e_int = 0.
        state = [error, float(obs.roll_rate_rad_s), sign * float(obs.steer_rad), self.e_int]
        speed = float(obs.forward_speed_m_s)
        K = self.gain(speed)
        raw = sum(k * x for k, x in zip(K, state))
        command = math.copysign(min(abs(raw), c['u_max_rad_s']), raw)
        self.rate_command = sign * command
        self.latest = {'lqi_speed_m_s': speed, 'lqi_e_int': self.e_int, 'lqi_u_raw_rad_s': raw,
                       'lqi_u_cmd_rad_s': command, 'lqi_rate_saturated': abs(raw) > c['u_max_rad_s'],
                       'lqi_phi_ref_rad': self.phi_ref, **self.latest_path,
                       **{f'lqi_K{i}': float(k) for i, k in enumerate(K)}}

    def update(self, obs):
        """Return the steering-joint angle target in radians."""
        c = self.config
        t = float(obs.time_s)
        values = [t, obs.roll_rad, obs.roll_rate_rad_s, obs.steer_rad, obs.forward_speed_m_s]
        if not all(math.isfinite(float(v)) for v in values):
            raise ValueError('LQI observations must be finite.')
        if self.last_time is not None and t < self.last_time:
            self.reset()
        if self.angle_command is None:
            self.angle_command = float(obs.steer_rad)
            self.last_time = t
            self.next_update = t
        # Optional [[time_s, phi_ref_rad], ...] steps; empty keeps phi_ref as set.
        schedule = c.get('phi_ref_schedule') or []
        if schedule:
            self.phi_ref = float(c.get('phi_ref_rad', 0.))
            for start, value in schedule:
                if t >= start:
                    self.phi_ref = float(value)
        # Ramp the position target at the held rate since the previous call.
        self.angle_command += self.rate_command * (t - self.last_time)
        self.last_time = t
        if t >= self.next_update - 1e-9:
            self._outer_update(obs)
            self.next_update += c['control_period_s']
        steer = float(obs.steer_rad)
        # Keep the integrated target near the measured angle (servo anti-windup).
        leash = c['servo_leash_rad']
        self.angle_command = min(max(self.angle_command, steer - leash), steer + leash)
        limit = c['steer_limit_rad']
        self.angle_command = min(max(self.angle_command, -limit), limit)
        self.latest['lqi_angle_command_rad'] = self.angle_command
        return self.angle_command

    def telemetry(self):
        return dict(self.latest)


_controller = None


def _instance():
    global _controller
    if _controller is None:
        _controller = GainScheduledLQI()
    return _controller


def control(obs):
    """Runner/ROS entry point: returns a steering angle target (angle input mode)."""
    if getattr(obs, 'input_mode', 'angle') != 'angle':
        raise ValueError('LQI returns a steering angle; use angle input mode.')
    return _instance().update(obs)


def reset():
    _instance().reset()


def telemetry():
    return _instance().telemetry()
