# 平衡控制接口 / Balance-control API

`balance_env.py` contains `BalanceEnv` and immutable `Observation`. Units are SI; angles/rates are radians/radians per second. There is no built-in balance or speed controller. Default control period1ms, physics step50µs, tire update0.2ms.

```python
from balance_env import BalanceEnv
env = BalanceEnv(speed=8.)
obs = env.observe()
obs = env.step(2.0)             # steering torque, Nm
obs = env.step_angle(0.02)      # angle target, rad; torque-limited PD servo
obs = env.reset(speed=8.)       # cached suspension equilibrium + initial speed
```

`step` advances exactly one control period and clips steering actuator torque to ±10Nm by default. `step_angle` uses kp=5000Nm/rad, kd=50Nm·s/rad, then clips torque. Angle targets are within±0.65rad. Persistent targets can saturate; this is not an ideal position actuator. Front fork, handlebar and wheel rotate together around the inclined steering joint.

`observe()` returns time_s, roll_rad, roll_rate_rad_s, steer_rad, steer_rate_rad_s, yaw_rad, yaw_rate_rad_s, forward_speed_m_s, x_m, y_m, body_ground_contacts and applied_steering_torque_Nm. Euler-angle rates use the chassis frame, not the body's inertial principal-axis frame. Actual applied torque differs from unclipped commands and angle targets.

Use `set_disturbance(force_world_N=None, torque_world_Nm=None)` for external world-frame loads; tire code owns qfrc_applied. `model` and `data` are exposed for rendering. `reset` clears disturbances and simulator history; external controllers must reset their own memory.

External controller module:

```python
integral = 0.0

def reset():
    global integral
    integral = 0.0

def control(obs):
    # Return Nm for torque mode or radians for angle mode.
    return 0.0
```

Direct runner imports `module:function`, calls once per1ms state and invokes module.reset on Restart. ROS wrapper supplies equivalent fields plus input_mode/control_dt_s and uses a new run_id to invoke reset. ROS modules must supply reset, including no-op reset for stateless algorithms.

Main UI: `./open_dashboard.sh` (system Python + physics subprocess). Pause/Resume/Restart buttons; Space/R in focused3D window. Restart appends a new CSV trial_id and resets time. CSV uses radians, plot uses degrees. `python3 plot_signals.py CSV` exports PNG/PDF. ROS services and UI are documented in ros2/README.md.

Scope: approximate tires and crash geometry, fixed rider, TUM parameters rather than calibratedTCMax. Successful transport and small-disturbance tests do not prove full-range balance or real-time hardware suitability. No timestep changes were made in this cleanup.
