"""Steering actuator model from configs/lqi.json 'actuator' (e.g. CubeMars AKH70-48).

- Reflected rotor inertia (rotor inertia x ratio^2) becomes MuJoCo armature on the
  steering joint, and back-drive torque becomes joint friction loss. Both belong to
  the vehicle, so they apply whichever controller drives the steering.
- The available torque follows the motor's speed line: in the motoring direction
  it falls linearly from the rated torque at rated speed to zero at no-load speed,
  and is never more than torque_limit_Nm. Braking torque is limited only by that.
The position loop is a PD on the steering-angle target (servo_kp/kd in the config).
"""
import math

from lqi.controller import load_config


def actuator_config(controller_config=None):
    config = controller_config if controller_config and 'actuator' in controller_config else load_config()
    return config.get('actuator') or None


def apply(env, act):
    """Set rotor inertia, friction and the torque limit on env (idempotent)."""
    dof = env.steer.dofadr[0]
    env.model.dof_armature[dof] = act['reflected_inertia_kg_m2'] if act else 0.
    env.model.dof_frictionloss[dof] = act['backdrive_friction_Nm'] if act else 0.
    if act:
        env.torque_limit_Nm = act['torque_limit_Nm']
        env.model.actuator_ctrlrange[env.actuator] = [-act['torque_limit_Nm'], act['torque_limit_Nm']]


def servo_torque(env, target, config):
    """PD position loop of the servo, before the actuator's limits."""
    angle = float(env.data.qpos[env.steer.qposadr[0]])
    rate = float(env.data.qvel[env.steer.dofadr[0]])
    return config['servo_kp_Nm_rad'] * (target - angle) - config['servo_kd_Nm_s_rad'] * rate


def limit(env, torque, act):
    """Clip a torque request to the torque-speed envelope."""
    if not act:
        return torque
    rate = float(env.data.qvel[env.steer.dofadr[0]])
    peak = act['torque_limit_Nm']
    if torque * rate > 0:  # motoring: the speed line limits it
        line = act['rated_torque_Nm'] * (act['no_load_speed_rad_s'] - abs(rate)) / (
            act['no_load_speed_rad_s'] - act['rated_speed_rad_s'])
        peak = max(0., min(peak, line))
    return math.copysign(min(abs(torque), peak), torque)
