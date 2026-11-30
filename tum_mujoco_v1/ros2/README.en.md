# ROS2 integration

[中文](README.md) · [Project README](../README.en.md)

Verified locally with ROS2 Lyrical/system Python3.14 and MuJoCo/Python3.12 in `.venv`. A JSON-pipe physics worker avoids binary ABI conflicts. Use the same ROS_DOMAIN_ID in all terminals.

In each terminal:

```bash
source /opt/ros/lyrical/setup.bash
cd "/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1"
```

Terminal 1, controller:

```bash
python3 ros2/run_controller.py --ros-args -p controller:=roll_pid_controller:control
```

Terminal 2, simulation, viewer and recording:

```bash
python3 ros2/run_sim.py --ros-args \
  -p speed:=4.0 -p duration:=10.0 -p roll_pulse_Nm:=20.0 \
  -p pulse_start_s:=1.0 -p pulse_duration_s:=0.2 \
  -p viewer:=true -p hold:=true \
  -p output:="$(pwd)/results/runs/ros.csv"
```

Terminal 3, live plots and Pause/Resume/Restart buttons:

```bash
python3 ros2/live_dashboard.py results/runs/ros.csv
```

Space toggles pause and R restarts when the 3D window has focus. Reset restores initial state/speed, disturbance timing and PID history, changes run_id and increments CSV trial_id. Hold keeps the finished run open; Restart repeats it. Closing the plot panel leaves ROS running. Close the viewer or Ctrl+C the simulation terminal to stop physics; Ctrl+C the controller separately. Omit viewer for headless runs; omit hold for automatic completion.

The 4 m/s PID example falls. Use another speed or `controller:=ros2_example_controller:control` for zero-torque comparison. Simulation defaults are speed8 m/s and no disturbance; specify the experiment explicitly.

| Interface | Type / purpose |
|---|---|
| /balance/state | std_msgs/String JSON observation, run_id, seq, mode, trial_id, paused, finished |
| /balance/command | std_msgs/String JSON schema=1, run_id, seq, mode, value |
| /clock | rosgraph_msgs/Clock simulation time; resets to zero |
| /balance/pause | std_srvs/SetBool; true pauses, false resumes |
| /balance/reset | std_srvs/Trigger; queues reset and controller reset handshake |

```bash
ros2 service call /balance/pause std_srvs/srv/SetBool '{data: true}'
ros2 service call /balance/pause std_srvs/srv/SetBool '{data: false}'
ros2 service call /balance/reset std_srvs/srv/Trigger '{}'
```

Service success acknowledges acceptance; a new state/run_id marks reset completion. One in-flight physics period can finish after pause. A completed trial needs reset, not resume.

Commands must match current run_id/seq/mode. Each accepted command advances one simulated control period; stale commands are rejected. Control period is1ms, physics step50µs. Lockstep is not a wall-clock real-time guarantee. Missing-controller timeout defaults to5s and is suspended while paused.

For angle targets use `input_mode:=angle` and a controller returning radians within ±0.65rad. The internal PD servo limits actual torque to ±10Nm by default; the example torque PID cannot be used unchanged in angle mode.

External modules supply `control(obs)` and `reset()`. Reset must clear integrators/filter/history; stateless modules supply a no-op reset. Observations are SimpleNamespace objects and include input_mode/control_dt_s. The same algorithm can run inside the ROS wrapper, but real hardware still requires sensor/frame/unit adaptation, actuator mapping, latency and safe shutdown.

CSV records every1ms sample including roll_rad, steer_rad and applied_steering_torque_Nm; command targets and actual torque are distinct. A new launch overwrites the output; resets append trials. Export PNG/PDF with angles in degrees:

```bash
python3 plot_signals.py results/runs/ros.csv
python3 tests/check_run_controls.py
python3 ros2/check_ros2_bridge.py
python3 ros2/check_ros2_pid.py
```

Actual process checks pass for pause/reset/resume, torque/angle/timeout, and2000-step PID/zero runs with deterministic command replay. Desktop GUI interaction cannot be tested from this tool environment. Other ROS distributions and real-vehicle deployment remain unverified.

The package under ros2/tcmax_balance_bridge can be placed in a colcon workspace; inspect setup.py for installed entrypoint names. When installed elsewhere, set model_dir to this model directory. Local validation uses the direct Python launchers above.
