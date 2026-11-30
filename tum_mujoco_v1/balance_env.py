"""Fixed-period steering-torque interface; no built-in balance controller.

Angles use radians. Positive steering torque follows the MJCF steer joint axis.
The control period and the internal physics timestep are independent.
"""
import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, asdict

import mujoco
import numpy as np

from tire_forces import ROOT, TireDynamics
from suspension import Suspension
from crash_contact import crash_state


@dataclass(frozen=True)
class Observation:
    time_s: float
    roll_rad: float
    roll_rate_rad_s: float
    steer_rad: float
    steer_rate_rad_s: float
    yaw_rad: float
    yaw_rate_rad_s: float
    forward_speed_m_s: float
    x_m: float
    y_m: float
    body_ground_contacts: int
    applied_steering_torque_Nm: float

    def to_dict(self):
        return asdict(self)


class BalanceEnv:
    """step(torque_Nm) holds a torque for one control period.

    Native MuJoCo data/model are exposed for viewer integration. Tire forces own
    qfrc_applied; use set_disturbance() for external chassis forces and torques.
    No drive, brake, speed, path or balance controller is installed here.
    """
    def __init__(self, control_dt=.001, physics_dt=.00005, speed=8.,
                 torque_limit_Nm=10., tire_update_dt=.0002):
        values = [control_dt, physics_dt, speed, torque_limit_Nm, tire_update_dt]
        if not all(math.isfinite(x) for x in values):
            raise ValueError('Settings must be finite.')
        if min(control_dt, physics_dt, torque_limit_Nm, tire_update_dt) <= 0:
            raise ValueError('Periods and torque limit must be positive.')
        ratio = control_dt / physics_dt
        if ratio < 1 or not math.isclose(ratio, round(ratio), abs_tol=1e-8):
            raise ValueError('control_dt must be an integer multiple of physics_dt.')
        self.control_dt = control_dt
        self.substeps = round(ratio)
        self.torque_limit_Nm = torque_limit_Nm
        self.model = mujoco.MjModel.from_xml_path(str(ROOT / 'models/motorcycle_tire_forces.xml'))
        self.data = mujoco.MjData(self.model)
        self.model.opt.timestep = physics_dt
        self.actuator = self.model.actuator('steering_torque').id
        # This runner explicitly clips the torque, then uses the same native
        # torque actuator. Old models and their ctrlrange remain untouched.
        self.model.actuator_ctrlrange[self.actuator] = [-torque_limit_Nm, torque_limit_Nm]
        self.chassis = self.model.body('chassis').id
        self.steer = self.model.joint('steer')
        self.tires = TireDynamics(self.model, update_steps=max(1, round(tire_update_dt / physics_dt)))
        self.tire_update_dt = self.tires.update_steps * physics_dt
        self.groups = json.loads((ROOT / 'configs/motorcycle.json').read_text())['groups']
        self.disturbance = np.zeros(6)
        self.applied_torque = 0.
        self._settled = None
        self.reset(speed)

    def _check(self):
        if self.data.warning.number.any() or not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError('Simulation produced a numerical warning or non-finite state; stop this run.')

    def _prepare_upright_pose(self):
        """Settle suspension in a temporary upright model, then release constraints."""
        xml = ET.parse(ROOT / 'models/motorcycle_tire_forces.xml').getroot()
        xml.find('compiler').set('meshdir', str(ROOT / 'assets'))
        xml.find('option').set('timestep', '.00005')
        chassis = xml.find(".//body[@name='chassis']")
        chassis.remove(chassis.find('freejoint'))
        for name, kind, axis in [('prepare_x', 'slide', '1 0 0'),
                                  ('prepare_z', 'slide', '0 0 1'),
                                  ('prepare_pitch', 'hinge', '0 1 0')]:
            ET.SubElement(chassis, 'joint', name=name, type=kind,
                          axis=axis, limited='false')
        fork = xml.find(".//body[@name='fork_upper']")
        fork.remove(fork.find("joint[@name='steer']"))
        actuators = xml.find('actuator')
        if actuators is not None:
            for actuator in list(actuators):
                if actuator.get('joint') == 'steer':
                    actuators.remove(actuator)
        temporary = mujoco.MjModel.from_xml_string(ET.tostring(xml, encoding='unicode'))
        state = mujoco.MjData(temporary)
        suspension = Suspension(temporary)
        for _ in range(round(5.0 / temporary.opt.timestep)):
            suspension.step(state)
            if state.warning.number.any() or not np.isfinite(state.qpos).all():
                raise RuntimeError('Numerical failure during upright preparation.')
        mujoco.mj_forward(temporary, state)
        metrics = suspension.observe(state)
        maximum_velocity = float(np.max(np.abs(state.qvel)))
        if maximum_velocity > .001 or metrics['closure_error_m'] > .0001:
            raise RuntimeError('Upright preparation did not reach suspension equilibrium.')
        pose = self.model.qpos0.copy()
        root = self.model.joint('root').qposadr[0]
        body_id = temporary.body('chassis').id
        pose[root:root+3] = state.xpos[body_id]
        pose[root+3:root+7] = state.xquat[body_id]
        for i in range(self.model.njnt):
            joint = self.model.joint(i)
            if joint.name in ['root', 'steer']:
                continue
            if int(joint.type[0]) not in [int(mujoco.mjtJoint.mjJNT_HINGE),
                                          int(mujoco.mjtJoint.mjJNT_SLIDE)]:
                raise RuntimeError('Unsupported joint type during pose transfer.')
            other = temporary.joint(joint.name)
            pose[joint.qposadr[0]] = state.qpos[other.qposadr[0]]
        pose[self.steer.qposadr[0]] = 0.
        self.initialization_info = {
            'method': 'upright_preparation_v2',
            'preparation_max_abs_velocity': maximum_velocity,
            'preparation_closure_error_m': metrics['closure_error_m'],
            'temporary_constraints_released': True,
        }
        return pose

    def _wheel_ground_gaps(self):
        """Return exact ellipsoid support distances above the horizontal road."""
        road = self.model.geom('road').id
        gaps = []
        for name in ['front_wheel_collision', 'rear_wheel_collision']:
            geom = self.model.geom(name)
            if int(geom.type[0]) != int(mujoco.mjtGeom.mjGEOM_ELLIPSOID):
                raise RuntimeError('Reset contact matching requires ellipsoid tires.')
            rotation = self.data.geom_xmat[geom.id].reshape(3, 3)
            support = np.linalg.norm(rotation[2, :] * geom.size)
            gaps.append(self.data.geom_xpos[geom.id, 2] - support
                        - self.data.geom_xpos[road, 2])
        return np.asarray(gaps)

    def reset(self, speed=8., *, roll_rad=0., steer_rad=0.):
        values = [speed, roll_rad, steer_rad]
        if not all(math.isfinite(value) for value in values):
            raise ValueError('Reset speed and angles must be finite.')
        if abs(roll_rad) > math.radians(10.):
            raise ValueError('Initial roll must be within +/-10 degrees.')
        lower, upper = self.model.jnt_range[self.steer.id]
        if not lower <= steer_rad <= upper:
            raise ValueError('Initial steering angle exceeds the joint range.')
        if self._settled is None:
            self._settled = self._prepare_upright_pose()
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:] = self._settled
        mujoco.mj_forward(self.model, self.data)
        reference_gaps = self._wheel_ground_gaps()
        root = self.model.joint('root').qposadr[0]
        w, x, y, z = self.data.qpos[root+3:root+7]
        pitch = math.asin(float(np.clip(2*(w*y-z*x), -1., 1.)))
        height = float(self.data.qpos[root+2])
        self.data.qpos[self.steer.qposadr[0]] = steer_rad

        def place(new_height, new_pitch):
            # ZYX orientation with zero yaw preserves the requested Euler roll.
            cp, sp = math.cos(new_pitch/2), math.sin(new_pitch/2)
            cr, sr = math.cos(roll_rad/2), math.sin(roll_rad/2)
            self.data.qpos[root+2] = new_height
            self.data.qpos[root+3:root+7] = [cp*cr, cp*sr, sp*cr, -sp*sr]
            mujoco.mj_forward(self.model, self.data)
            return self._wheel_ground_gaps()

        # Match both original tire penetrations instead of tilting into the road.
        for _ in range(8):
            gaps = place(height, pitch)
            error = gaps - reference_gaps
            if np.max(np.abs(error)) < 1e-9:
                break
            epsilon = 1e-6
            derivative = (place(height, pitch+epsilon) - gaps) / epsilon
            correction = np.linalg.solve(np.column_stack([np.ones(2), derivative]), -error)
            height += float(correction[0])
            pitch += float(correction[1])
        residual = float(np.max(np.abs(place(height, pitch) - reference_gaps)))
        if residual > 1e-7:
            raise RuntimeError('Could not match initial wheel-ground contacts.')
        self.data.qvel[root:root+6] = 0.
        self.data.qvel[root] = speed
        for wheel, group, suffix in [('front_wheel', 'Group_Front_wheel', 'FW'),
                                     ('rear_wheel', 'Group_Rear_wheel', 'RW')]:
            joint = self.model.joint(wheel + '_spin')
            self.data.qvel[joint.dofadr[0]] = speed / self.groups[group]['r_' + suffix]
        self.disturbance[:] = 0.
        self.applied_torque = 0.
        self.tires.reset()
        # Discard solver history from the temporary pose/contact iterations.
        self.data.qacc_warmstart[:] = 0.
        mujoco.mj_forward(self.model, self.data)
        self._check()
        self.reset_info = {'roll_rad': roll_rad, 'steer_rad': steer_rad,
                           'wheel_gap_matching_error_m': residual}
        return self.observe()

    def set_disturbance(self, force_world_N=(0., 0., 0.), torque_world_Nm=(0., 0., 0.)):
        """World-frame force/torque at chassis COM, held until cleared."""
        value = np.asarray([*force_world_N, *torque_world_Nm], dtype=float)
        if value.shape != (6,) or not np.isfinite(value).all():
            raise ValueError('Supply two finite three-component vectors.')
        self.disturbance[:] = value

    def step_angle(self, steering_angle_rad, *, kp_Nm_rad=5000., kd_Nm_s_rad=50.):
        """Track a steering-joint angle with a torque-limited PD inner loop.

        This is a steering servo, not a balance controller. The outer controller
        supplies the target each control period. No qpos/qvel are overwritten.
        Targets outside the mechanical joint range are rejected explicitly.
        """
        values = [steering_angle_rad, kp_Nm_rad, kd_Nm_s_rad]
        if not all(math.isfinite(v) for v in values) or kp_Nm_rad <= 0 or kd_Nm_s_rad < 0:
            raise ValueError('Angle/gains must be finite, kp positive and kd non-negative.')
        lower, upper = self.model.jnt_range[self.steer.id]
        if not lower <= steering_angle_rad <= upper:
            raise ValueError(f'Steering target must be within [{lower:g}, {upper:g}] radians.')
        angle = float(self.data.qpos[self.steer.qposadr[0]])
        rate = float(self.data.qvel[self.steer.dofadr[0]])
        torque = kp_Nm_rad * (steering_angle_rad - angle) - kd_Nm_s_rad * rate
        return self.step(torque)

    def step(self, steering_torque_Nm=0.):
        if not math.isfinite(steering_torque_Nm):
            raise ValueError('Steering torque must be finite.')
        self.applied_torque = float(np.clip(steering_torque_Nm, -self.torque_limit_Nm, self.torque_limit_Nm))
        for _ in range(self.substeps):
            self.data.ctrl[:] = 0.
            self.data.ctrl[self.actuator] = self.applied_torque
            self.data.xfrc_applied[:] = 0.
            self.data.xfrc_applied[self.chassis] = self.disturbance
            self.tires.step(self.data)
            self._check()
        return self.observe()

    def observe(self):
        mujoco.mj_forward(self.model, self.data)
        w, x, y, z = self.data.xquat[self.chassis]
        roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
        yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY, self.chassis, velocity, 0)
        forward = self.data.xmat[self.chassis].reshape(3, 3)[:, 0]
        # Euler roll derivative, rather than just angular velocity along local X.
        # MuJoCo's body-local object velocity uses the inertial frame. Its
        # orientation may differ from the chassis frame because full inertia
        # is diagonalized. Transform the world angular velocity explicitly.
        body_angular_velocity = self.data.xmat[self.chassis].reshape(3, 3).T @ velocity[:3]
        pitch = math.asin(float(np.clip(2*(w*y-z*x), -1., 1.)))
        c = math.cos(pitch)
        if abs(c) < 1e-6:
            raise RuntimeError('Euler-angle observation is singular at this pitch.')
        p, q, r = body_angular_velocity
        roll_rate = p + (q*math.sin(roll)+r*math.cos(roll))*math.tan(pitch)
        yaw_rate = (q*math.sin(roll)+r*math.cos(roll))/c
        contacts, _ = crash_state(self.model, self.data)
        return Observation(float(self.data.time), roll, float(roll_rate),
                           float(self.data.qpos[self.steer.qposadr[0]]),
                           float(self.data.qvel[self.steer.dofadr[0]]), yaw, float(yaw_rate),
                           float(velocity[3:] @ forward), float(self.data.xpos[self.chassis, 0]),
                           float(self.data.xpos[self.chassis, 1]), contacts, self.applied_torque)
