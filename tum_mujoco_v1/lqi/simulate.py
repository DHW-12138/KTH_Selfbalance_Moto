"""Closed-loop scenarios and metrics for the LQI on the unchanged nonlinear model.

Each scenario starts from the upright_preparation_v2 pose at a constant
initial speed (no drive or speed controller), with optional initial roll and
steering, a half-cosine chassis roll-torque pulse and a roll-reference step.
The steering servo is the existing torque-limited PD angle loop.
"""
import math

import numpy as np

from lqi import actuator

FALL_ROLL_RAD = math.radians(30.)
SETTLE_ROLL_RAD = math.radians(0.1)
SETTLE_RATE_RAD_S = math.radians(0.5)


def scenario(speed, roll_deg=0., steer_deg=0., duration=5., pulse_Nm=0., pulse_start=1.,
             pulse_width=.2, phi_ref_deg=0., phi_ref_time=1., lateral_N=0., name=None):
    """pulse_Nm: half-cosine chassis roll torque; lateral_N: same-timed world-Y push at the COM."""
    return {'name': name or f'v{speed:g}_r{roll_deg:g}_p{pulse_Nm:g}_ref{phi_ref_deg:g}',
            'speed': speed, 'roll_deg': roll_deg, 'steer_deg': steer_deg, 'duration': duration,
            'pulse_Nm': pulse_Nm, 'pulse_start': pulse_start, 'pulse_width': pulse_width,
            'phi_ref_deg': phi_ref_deg, 'phi_ref_time': phi_ref_time, 'lateral_N': lateral_N}


def disturbance(env, case, t):
    """Apply the scheduled chassis disturbance; returns (roll torque, lateral force)."""
    phase = (t - case['pulse_start']) / case['pulse_width']
    shape = .5 * (1 - math.cos(2 * math.pi * phase)) if 0 <= phase <= 1 else 0.
    torque, force = case['pulse_Nm'] * shape, case.get('lateral_N', 0.) * shape
    env.set_disturbance(force_world_N=(0., force, 0.),
                        torque_world_Nm=torque * env.data.xmat[env.chassis].reshape(3, 3)[:, 0])
    return torque, force


def run(env, controller, case, record=False, sense=None):
    """Simulate one case; returns (metrics, rows). rows is empty unless record.

    controller.input_mode 'angle' (default) uses the servo gains in its config;
    'torque' applies the returned torque directly. sense(obs) may alter what the
    controller sees (delay, noise) without changing the simulated state.
    """
    c = controller.config
    angle_mode = getattr(controller, 'input_mode', 'angle') == 'angle'
    act = actuator.actuator_config(c)
    actuator.apply(env, act)
    servo = c if angle_mode else None
    obs = env.reset(case['speed'], roll_rad=math.radians(case['roll_deg']),
                    steer_rad=math.radians(case['steer_deg']))
    controller.reset()
    limit = env.torque_limit_Nm
    rows, roll_error, rate_sat, torque_sat, peak_torque, peak_steer = [], [], 0, 0, 0., 0.
    path = []
    previous_rate, rate_variation, updates = 0., 0., 0
    status, steps = 'completed', 0
    total = round(case['duration'] / env.control_dt)
    while steps < total:
        t = obs.time_s
        controller.phi_ref = math.radians(case['phi_ref_deg']) if t >= case['phi_ref_time'] else 0.
        pulse, push = disturbance(env, case, t)
        update_before = controller.next_update
        target = controller.update(sense(obs) if sense else obs)
        if controller.next_update != update_before:
            updates += 1
            rate_sat += bool(controller.latest.get('lqi_rate_saturated'))
            rate_variation += abs(controller.rate_command - previous_rate)
            previous_rate = controller.rate_command
        request = actuator.servo_torque(env, target, servo) if angle_mode else target
        obs = env.step(actuator.limit(env, request, act))
        steps += 1
        torque_sat += abs(obs.applied_steering_torque_Nm) >= limit - 1e-9
        peak_torque = max(peak_torque, abs(obs.applied_steering_torque_Nm))
        peak_steer = max(peak_steer, abs(obs.steer_rad))
        roll_error.append((obs.time_s, obs.roll_rad - controller.phi_ref, obs.roll_rate_rad_s))
        path.append((obs.y_m, obs.yaw_rad))
        if record:
            rows.append({**obs.to_dict(), 'steering_command': target, 'roll_disturbance_Nm': pulse,
                         'lateral_disturbance_N': push, **controller.telemetry()})
        if abs(obs.roll_rad) >= FALL_ROLL_RAD or obs.body_ground_contacts:
            status = 'fall'
            break
    times = np.array([r[0] for r in roll_error])
    errors = np.array([r[1] for r in roll_error])
    rates = np.array([r[2] for r in roll_error])
    outside = (np.abs(errors) >= SETTLE_ROLL_RAD) | (np.abs(rates) >= SETTLE_RATE_RAD_S)
    last_outside = float(times[np.nonzero(outside)[0][-1]]) if outside.any() else 0.
    recovered = status == 'completed' and times[-1] - last_outside >= 1. - 1e-9
    # Settling is measured after the latest excitation (initial state, pulse or reference step).
    excitation = max(case['pulse_start'] + case['pulse_width'] if case['pulse_Nm'] or case.get('lateral_N') else 0.,
                     case['phi_ref_time'] if case['phi_ref_deg'] else 0.)
    metrics = {
        'name': case['name'], 'status': status, 'recovered': bool(recovered),
        'duration_s': float(obs.time_s),
        'settling_s': max(0., last_outside - excitation) if recovered else None,
        'iae_roll_rad_s': float(np.sum(np.abs(errors)) * env.control_dt),
        'ise_roll_rad2_s': float(np.sum(errors**2) * env.control_dt),
        'peak_roll_error_deg': float(np.degrees(np.max(np.abs(errors)))),
        'final_roll_error_deg': float(np.degrees(errors[-1])),
        'rate_saturation_fraction': rate_sat / max(updates, 1),
        'torque_saturation_fraction': torque_sat / max(steps, 1),
        'peak_torque_Nm': peak_torque, 'peak_steer_deg': math.degrees(peak_steer),
        'rate_command_variation_rad_s': rate_variation,
        'final_speed_m_s': float(obs.forward_speed_m_s),
        'max_abs_y_m': float(max(abs(p[0]) for p in path)),
        'final_y_m': float(path[-1][0]),
        'final_yaw_deg': math.degrees(path[-1][1]),
    }
    return metrics, rows
