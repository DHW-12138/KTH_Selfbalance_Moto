"""Local 4 m/s steering-torque feedback, identified on the TC Max approximation.

Use radians and radians/second. Update every 10 ms and hold torque between
updates. These gains are a simulation baseline, not real-vehicle calibration.
The controller regulates roll and steering, not heading, position or speed.
"""
import math


class LinearBalanceController:
    gains = (428.44934907804526, 57.62873126460001,
             63.64158825675285, 3.3964955823256644)
    control_dt_s = .01
    nominal_speed_m_s = 4.

    def __init__(self, torque_limit_Nm=10.):
        if not math.isfinite(torque_limit_Nm) or torque_limit_Nm <= 0:
            raise ValueError('Torque limit must be finite and positive.')
        self.torque_limit_Nm = torque_limit_Nm

    def torque(self, observation):
        values = (observation.roll_rad, observation.roll_rate_rad_s,
                  observation.steer_rad, observation.steer_rate_rad_s)
        if not all(math.isfinite(value) for value in values):
            raise ValueError('Controller observations must be finite.')
        command = -sum(gain * value for gain, value in zip(self.gains, values))
        return max(-self.torque_limit_Nm, min(self.torque_limit_Nm, command))
