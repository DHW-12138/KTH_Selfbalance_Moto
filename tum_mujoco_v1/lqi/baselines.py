"""Comparison controllers and sensing perturbations for LQI validation."""
import collections
import math
import random
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'rl'))
from linear_controller import LinearBalanceController  # noqa: E402


class HeldTorque:
    """Torque-mode controller held for its own period, with the LQI run() interface."""
    input_mode = 'torque'

    def __init__(self, law=None, period=.01):
        self.law, self.period = law, period
        self.config = {}
        self.reset()

    def reset(self):
        self.next_update, self.torque, self.phi_ref = None, 0., 0.
        self.rate_command, self.latest = 0., {}

    def update(self, obs):
        if self.next_update is None:
            self.next_update = obs.time_s
        if obs.time_s >= self.next_update - 1e-9:
            self.torque = self.law(obs) if self.law else 0.
            self.next_update += self.period
        return self.torque

    def telemetry(self):
        return {}


def existing_lqr():
    """Four-state torque LQR identified at 4 m/s (rl/linear_controller.py)."""
    controller = LinearBalanceController()
    return HeldTorque(controller.torque, controller.control_dt_s)


def zero_torque():
    return HeldTorque(None)


class Delay:
    """Controller sees the observation from `delay_s` earlier."""
    def __init__(self, delay_s, dt=.001):
        self.buffer = collections.deque(maxlen=max(1, round(delay_s / dt)) + 1)

    def __call__(self, obs):
        self.buffer.append(obs)
        return replace(self.buffer[0], time_s=obs.time_s)


class Noise:
    """Gaussian roll/roll-rate/steer measurement noise with a fixed seed."""
    def __init__(self, roll_deg=.1, rate_deg_s=.5, steer_deg=.05, seed=0):
        self.sigma = [math.radians(x) for x in (roll_deg, rate_deg_s, steer_deg)]
        self.random = random.Random(seed)

    def __call__(self, obs):
        g = self.random.gauss
        return replace(obs, roll_rad=obs.roll_rad + g(0, self.sigma[0]),
                       roll_rate_rad_s=obs.roll_rate_rad_s + g(0, self.sigma[1]),
                       steer_rad=obs.steer_rad + g(0, self.sigma[2]))
