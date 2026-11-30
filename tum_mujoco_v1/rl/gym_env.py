"""Minimal rider-free motorcycle environment for Gymnasium interface checks."""
import sys
from pathlib import Path

import gymnasium as gym
import numpy as np
from gymnasium import spaces

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from balance_env import BalanceEnv
class MotorcycleEnv(gym.Env):
    metadata = {"render_modes":[]}

    def __init__(self, speed=4.0, duration=5.0, initial_roll_deg=2.0, initial_steer_deg=0.5):
        super().__init__()

        if not np.isfinite(speed) or not np.isfinite(duration) or duration <= 0:
            raise ValueError("Speed must be finite and duration must be finite and positive.")

        self.speed = float(speed)
        self.duration = float(duration)
        if (not np.isfinite(initial_roll_deg) or not np.isfinite(initial_steer_deg)
                or not 0 <= initial_roll_deg < 10 or not 0 <= initial_steer_deg <= 5):
            raise ValueError('Invalid initial angle randomization range.')
        self.initial_roll_deg = float(initial_roll_deg)
        self.initial_steer_deg = float(initial_steer_deg)

        # Keep the existing 50 us physics step and 1 ms control period.
        self.sim = BalanceEnv(speed=self.speed)

        # Hold each policy action for 10 control periods (10 ms).
        self.action_repeat = 10

        self.action_space = spaces.Box(
            low = -1.0,
            high = 1.0,
            shape = (1,),
            dtype = np.float32,
        )

        # Use seven observations for the initial interface check.
        self.observation_space = spaces.Box(
            low = -np.inf,
            high = np.inf,
            shape = (7,),
            dtype = np.float32,
        )
        self.last_torque = 0.0
        self.episode_over = True

    def _observation(self, obs):
        # Normalize with fixed scales without clipping the observations.
        return np.array([
            obs.roll_rad / 0.52,
            obs.roll_rate_rad_s / 3.0,
            obs.steer_rad / 0.65,
            obs.steer_rate_rad_s / 5.0,
            obs.forward_speed_m_s / 10.0,
            obs.yaw_rate_rad_s / 3.0,
            self.last_torque / 10.0,
        ], dtype=np.float32)
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        options = options or {}
        # Draw symmetric initial angles with Gymnasium's seeded generator.
        roll = (float(options['roll_deg']) if 'roll_deg' in options else
                float(self.np_random.uniform(-self.initial_roll_deg, self.initial_roll_deg)))
        steer = (float(options['steer_deg']) if 'steer_deg' in options else
                 float(self.np_random.uniform(-self.initial_steer_deg, self.initial_steer_deg)))
        obs = self.sim.reset(speed=self.speed, roll_rad=np.deg2rad(roll),
                             steer_rad=np.deg2rad(steer))
        self.last_torque = 0.0
        self.episode_over = False

        if (
            abs(obs.roll_rad) >= np.deg2rad(10.0)
            or obs.body_ground_contacts > 0
        ):
            raise RuntimeError(
                "Initial pose is tilted or touching the ground; check initialization."
            )
        return self._observation(obs), obs.to_dict()
    def step(self, action):
        if self.episode_over:
            raise RuntimeError("Episode has ended; call reset() before step().")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (1,) or not np.isfinite(action).all():
            raise ValueError("Action must be a finite array with shape (1,).")
        torque = 10.0 * float(np.clip(action[0], -1.0, 1.0))
        previous_torque = self.last_torque
        reward = 0.0
        terminated = False
        truncated = False
        for _ in range(self.action_repeat):
            # Propagate numerical errors instead of treating them as ordinary failures.
            obs = self.sim.step(torque)

            # Keep the running reward positive within the torque limits.
            upright_reward = np.exp(
                -(obs.roll_rad / 0.15) ** 2
                - 0.1 * (obs.roll_rate_rad_s / 3.0) ** 2
            )
            effort_cost = 0.01 * (torque / 10.0) ** 2
            smoothness_cost = 0.01 * (
                (torque - previous_torque) / 10.0
            ) ** 2
            reward += (
                0.5 + upright_reward - effort_cost - smoothness_cost
            ) * self.sim.control_dt

            terminated = bool(
                abs(obs.roll_rad) >= np.deg2rad(30.0)
                or obs.body_ground_contacts > 0
            )
            truncated = bool(
                obs.time_s >= self.duration - 1e-9
            )

            # Check termination every 1 ms, including within an action hold.
            if terminated or truncated:
                break

        if terminated:
            reward -= 5.0

        self.last_torque = torque
        self.episode_over = terminated or truncated

        info = obs.to_dict()
        info["termination_reason"] = (
            "fall" if terminated
            else "time_limit" if truncated
            else ""
        )

        return (
            self._observation(obs),
            float(reward),
            terminated,
            truncated,
            info,
        )

    def close(self):
        # This headless environment creates no viewer or child process.
        pass
