"""Lumped steer-to-balance parameters of the MuJoCo model and the paper's plant.

The paper model treats the motorcycle as an inverted pendulum on a moving base:

    Ixx*phi_dd = m*g*h*sin(phi) - m*h*cos(phi)*(v^2/L*tan(d) + b*v/(L*cos(d)^2)*d_dot)

where d is the ground-plane front steering angle. MuJoCo steers about the
inclined steering axis, so d ~= steer_joint_angle*cos(caster) to first order.
Parameters are measured on the settled upright pose of the runtime model,
following the measurement checklist of the paper (L, m, b, h, Ixx).
"""
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
GRAVITY = 9.81


def _contact_point(model, data, name):
    """Lowest point of an ellipsoid tire on the horizontal road."""
    geom = model.geom(name)
    rotation = data.geom_xmat[geom.id].reshape(3, 3)
    shape = rotation @ np.diag(geom.size**2) @ rotation.T
    down = np.array([0., 0., -1.])
    return data.geom_xpos[geom.id] + shape @ down / math.sqrt(down @ shape @ down)


def measure(env):
    """Return paper parameters for the upright pose currently stored in env."""
    model, data = env.model, env.data
    mujoco.mj_forward(model, data)
    rear = _contact_point(model, data, 'rear_wheel_collision')
    front = _contact_point(model, data, 'front_wheel_collision')
    mass = float(np.sum(model.body_mass))
    com = np.sum(model.body_mass[:, None] * data.xipos, axis=0) / mass
    axis = (front - rear) / np.linalg.norm(front - rear)
    # Roll inertia about the line through both tire contact points.
    inertia = 0.
    for body in range(1, model.nbody):
        rotation = data.ximat[body].reshape(3, 3)
        own = rotation @ np.diag(model.body_inertia[body]) @ rotation.T
        offset = data.xipos[body] - rear
        offset -= axis * (offset @ axis)
        inertia += axis @ own @ axis + model.body_mass[body] * (offset @ offset)
    road = float(data.geom_xpos[model.geom('road').id, 2])
    caster = abs(json.loads((ROOT / 'configs/motorcycle.json').read_text())['geometry']['caster_angle_rad'])
    return {
        'm_kg': mass,
        'h_m': float(com[2] - road),
        'L_m': float(front[0] - rear[0]),
        'b_m': float(com[0] - rear[0]),
        'Ixx_kg_m2': float(inertia),
        'caster_rad': caster,
        'steer_ratio': math.cos(caster),
        'g_m_s2': GRAVITY,
        'source': 'models/motorcycle_tire_forces.xml, upright_preparation_v2 pose',
    }


def continuous_model(p, speed):
    """Linearized paper plant. State [phi, phi_dot, delta], input delta_dot.

    delta is the steering-joint angle; the ground steering angle is
    steer_ratio*delta. The sign convention (positive delta reduces positive
    roll acceleration) is applied by the controller's steer_sign setting.
    """
    m, h, L, b, I = p['m_kg'], p['h_m'], p['L_m'], p['b_m'], p['Ixx_kg_m2']
    k = p['steer_ratio']
    A = np.array([[0., 1., 0.],
                  [m*GRAVITY*h/I, 0., -m*h*speed**2*k/(L*I)],
                  [0., 0., 0.]])
    B = np.array([[0.], [-m*h*b*speed*k/(L*I)], [1.]])
    return A, B


def nonlinear_roll_acceleration(p, phi, delta, delta_dot, speed):
    """Full paper equation, used to sanity-check the linearization."""
    m, h, L, b, I = p['m_kg'], p['h_m'], p['L_m'], p['b_m'], p['Ixx_kg_m2']
    d = p['steer_ratio']*delta
    lateral = speed**2/L*math.tan(d) + b*speed/(L*math.cos(d)**2)*p['steer_ratio']*delta_dot
    return (m*GRAVITY*h*math.sin(phi) - m*h*math.cos(phi)*lateral)/I


def main():
    sys.path.insert(0, str(ROOT))
    from balance_env import BalanceEnv
    env = BalanceEnv(speed=4.)
    params = measure(env)
    output = ROOT / 'configs/lqi_plant.json'
    output.write_text(json.dumps(params, indent=2) + '\n')
    print(json.dumps(params, indent=2))


if __name__ == '__main__':
    main()
