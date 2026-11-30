# MuJoCo motorcycle control experiments

[中文](README.md) · [ROS2](ros2/README.en.md) · [Control API](BALANCE_INTERFACE.md) · [File guide](docs/FILE_GUIDE.md)

This project is based on TUMFTM motorcycle_model with the provisional TC Max mass and tire-geometry changes below. It exposes steering inputs for external balance algorithms; the example PID does not establish stability across all speeds.

## Parameter changes in effect (2026-10-25)

The original TUM model now provides a rider-free TC Max approximation. **It has not been calibrated to a real TC Max.** The following describes the current generated configuration, not a complete manufacturer dynamics dataset.

### Rider and mass budget

The top-level `rider_enable: false` in `configs/motorcycle.json` controls generation. Rider bodies, inertias, visuals and crash contacts are absent from the current XML. Original rider parameters remain available; enabling the flag and rebuilding restores the 45.094 kg fixed rider.

The provisional 101 kg vehicle target combines a published 79 kg battery-excluded vehicle mass with a 22 kg battery figure from another regional source; matching versions have not been confirmed. Component allocations below are modeling estimates, not manufacturer data. Battery mass is already included in the chassis aggregate.

| Component | JSON field | Original TUM mass, kg | Current estimate, kg |
|---|---|---:|---:|
| Chassis aggregate, including fixed battery/motor components | `m_Frame` | 153.716 | 70.5 |
| Upper fork / steering assembly | `m_upper_fork` | 9.3 | 5 |
| Lower fork | `m_lower_fork` | 6.5 | 2.5 |
| Front wheel assembly | `m_FW` | 11.9 | 8 |
| Rear swingarm | `m_swingarm` | 8 | 5 |
| Rear wheel assembly | `m_RW` | 14.7 | 10 |

These components total 101 kg. Two rear-link bodies each retain 0.001 kg numerical regularization mass, giving **101.002 kg** in the runtime model. These small masses are not measured component masses.

### Inertia matrices

All six matrices use `new inertia = original TUM inertia × current component mass / original TUM component mass`. Units are kg·m². JSON stores a symmetric 3×3 matrix in row-major order; Ixy and Iyz are zero and Ixz appears in both symmetric positions.

| JSON field | Ixx | Iyy | Izz | Ixz |
|---|---:|---:|---:|---:|
| `T_Frame` | 4.254968253 | 8.722973861 | 6.269673294 | 1.039732364 |
| `T_upper_fork` | 0.268817204 | 0.215053763 | 0.069892473 | 0.000000000 |
| `T_lower_fork` | 0.115384615 | 0.096153846 | 0.034615385 | 0.000000000 |
| `T_FW` | 0.181512605 | 0.325378151 | 0.181512605 | 0.000000000 |
| `T_swingarm` | 0.012500000 | 0.161875000 | 0.161875000 | 0.000000000 |
| `T_RW` | 0.260544218 | 0.434013605 | 0.260544218 | 0.000000000 |

This provisional method retains the original mass-distribution shape and centers of mass. Wheel inertias have only been mass-scaled; they have not been reidentified for the new tire dimensions or actual rim/tire/hub mass distributions.

### Tire geometry

Nominal front 90/80-17 and rear 120/70-17 sizes follow current official TC Max specifications. Outer radius is calculated as `rim diameter / 2 + tire width × aspect ratio`, not a loaded rolling radius.

| Parameter | Original TUM, m | Current, m |
|---|---:|---:|
| Front `r_FW` | 0.282 | 0.2879 |
| Front `rc_FW` | 0.060 | 0.045 |
| Rear `r_RW` | 0.297 | 0.2999 |
| Rear `rc_RW` | 0.095 | 0.060 |

The runtime contact ellipsoid uses `(r, rc, r)`. rc is provisionally half the nominal width and also shapes the visual cross-section; this does not reproduce a measured tire crown. Rim visual parameters are unchanged. rc also enters source TUM pneumatic-trail/aligning-moment equations, so these geometry changes affect evaluated tire moments as well as appearance.

### Parameters still based on TUM

Frame/fork/swingarm coordinates, centers of mass, approximately 1.409988 m wheelbase, steering geometry, suspension stiffness/preload/damping and rear linkage remain TUM-based. Wheelbase has not yet been changed to the published 1.347 m target. Fx/Fy/Mz equations, empirical coefficients, reference loads Fz0 and lateral relaxation parameters remain uncalibrated for TC Max. Fz0 must not simply be replaced by a static wheel load.

The control period remains 1 ms and physics timestep 50 µs. This parameter update did not change either period. Tire camber/load behavior and crash contacts remain approximate; preliminary algorithm experiments do not establish real-vehicle fidelity.

### Verification and rebuilding

All 8 XML models compile. After 5 seconds of planar suspension settling, front/rear support is 488.48/502.35 N, totaling 990.83 N and matching weight. Front lower-limit margin is approximately7.44 mm; rear lower-limit margin is 0.07839 rad. Neither suspension joint is on its limit. Rear-link closure error is approximately 3.07e-8 m, with zero numerical warnings. 54 tire-formula cases returned finite values; the full 3D model completed only a 0.1-second runtime check.

Static results use the planar cylinder-contact test model; the runtime model uses ellipsoid contacts. These checks do not establish dynamic stability or calibrated tire behavior. Historical rider-equipped/204.118 kg tests, PID results and GIFs do not validate the current 101.002 kg configuration.

Evidence: [rider merge](results/rider_merge/check.json), [inertia changes](results/inertia_scaling/changes.json), [inertia checks](results/inertia_scaling/check.json), [tire changes](results/tire_geometry_update/changes.json), [latest checks](results/tire_geometry_update/check.json). Backups are in `backups/` one directory above this model directory.

After editing JSON, rebuild and restart the application. The R key resets an already-loaded model and does not reload configuration:

```bash
.venv/bin/python build_model.py --steering
```

Sources: [Vmoto global specifications](https://vmoto.com/models/tcmax), [regional battery specifications](https://vmotosoco.ro/product/super-soco-tc-max/). Specifications vary by market/year; 101 kg remains a provisional combined estimate.

## Initialization revision (2026-10-25)

Production `BalanceEnv.reset()` now uses `upright_preparation_v2`: a temporary model settles suspension with roll/yaw/lateral motion and steering constrained, then transfers the pose by joint name to the original free model. Preparation constraints do not remain in episodes. Direct runners default to upright zero steering. The RL wrapper samples seeded symmetric uniform roll within +/-2 deg and steering within +/-0.5 deg. Height/pitch are corrected to match both baseline tire-ground gaps while preserving linkage closure. Reward, action mapping, observation dimension and physics timestep are unchanged.

64 seeded resets, wheel support, linkage closure and mirrored short rollouts passed; see [reset checks](results/rl_reset_v2/check.json). Exact symmetry with zero input is not evidence of self-stability. Legacy policies remain loadable but default initial states changed; historical trajectories and survival times are not directly comparable. New baselines are required. No training was performed in this revision.

## Start the viewer and live dashboard

Run in an Ubuntu desktop terminal:

```bash
cd "/home/hanswang/Data/Ubuntu files/Projects/tcmax_mujoco/tum_mujoco_v1"
./open_dashboard.sh
```

Two windows open: the MuJoCo 3D viewer and a signal dashboard with **Pause**, **Resume**, and **Restart test** buttons. Defaults: initial speed 4 m/s, duration 10 s, example PID, and a smooth roll-torque pulse with peak 20 Nm starting at 1 s and lasting 0.2 s. The historical rider-equipped 4 m/s example falls; PID performance has not been fully reevaluated for the current configuration.

Pause freezes simulation and controller updates. Resume continues from the same state. Restart restores suspension equilibrium, initial speed, disturbance timing and PID history, resets simulation time and increments `trial_id`; previous samples remain in the CSV. After the duration ends the windows stay open: use Restart, rather than Resume, to repeat. With keyboard focus in the 3D viewer, **Space** toggles pause and **R** restarts. Drag to orbit and scroll to zoom. Closing the dashboard stops its physics process; closing the 3D viewer ends the simulation.

```bash
./open_dashboard.sh --speed 8 --duration 10
./open_dashboard.sh --speed 4 --no-controller --roll-torque 20
./open_dashboard.sh --no-3d
```

Startup takes several seconds for suspension settling. Speed is an initial condition, not a constant-speed controller. Zero control leaves passive steering/tire forces active.

## Dependencies and headless runs

Physics uses `.venv/bin/python`; the dashboard uses system `python3` with Matplotlib and a GUI backend. No virtual-environment activation is needed. To create the physics environment:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

On Ubuntu, system packages `python3-matplotlib python3-tk` provide the dashboard dependencies. See `requirements-dashboard.txt`. Use the package manager if system Python rejects pip under its externally-managed policy.

```bash
.venv/bin/python run_balance.py --headless --speed 8 --duration 10 \
  --controller roll_pid_controller:control --roll-torque 20 \
  --output results/runs/headless.csv
```

## Recording and plotting

The dashboard refreshes every 200 ms and displays roll angle, steering angle and **actual applied steering torque**. CSV records every 1 ms control sample; display downsampling does not discard recorded data. Default output: `results/runs/dashboard.csv`. A new launch overwrites the same path; use `--output` for separate experiments.

| CSV field | Meaning / units |
|---|---|
| time_s | Simulation time within the trial, seconds |
| trial_id | Trial index, incremented on restart |
| roll_rad | Chassis roll, radians |
| steer_rad | Steering joint angle, radians |
| applied_steering_torque_Nm | Actual clipped actuator torque, Nm |
| steering_command | Controller output, Nm in torque mode or radians in angle mode |
| roll_rate_rad_s / steer_rate_rad_s | Angular rates, rad/s |
| forward_speed_m_s | Current longitudinal speed, m/s |
| body_ground_contacts | Chassis/rider ground-contact count |

Plots convert angles to degrees. The applied torque differs from an angle target or an unclipped command. Export all trials to PNG and PDF:

```bash
python3 plot_signals.py results/runs/dashboard.csv
```

## Model and API

The model includes a free chassis, an optional fixed rider (currently disabled), inclined steering axis, front fork/wheel, rear swingarm/wheel, preloaded suspension springs, asymmetric damping, rear linkage closure, gravity and approximate crash contacts. Tires combine source TUM Fx/Fy/Mz formulas with camber and lateral relaxation, using native ellipsoid normal contact. This is not a fully validated tire-deformation model.

`BalanceEnv` provides `reset(speed)`, `observe()`, `step(torque_Nm)`, `step_angle(target_rad)` and `set_disturbance()`. The entire front assembly moves with steering. Angle mode uses a PD torque servo, limited to ±10 Nm by default; it does not prescribe joint position. Default control period remains **1 ms**, physics timestep **50 µs**, tire update period **0.2 ms**. This cleanup does not change the timestep. There is no built-in speed/path/balance controller. PID settings are in `configs/roll_pid.json`.

The original TUM project is unchanged. Extracted parameters and source hashes are in `configs/`; `build_model.py` retains the full generation chain and intermediate MJCF models. Rebuilding overwrites generated models/configuration and is unnecessary for normal runs.

## ROS2 and validation

ROS uses the same pure Python control function through `/balance/state` and `/balance/command`, with `/balance/pause` and `/balance/reset` services, an optional 3D viewer and a separate live dashboard. See the [ROS2 guide](ros2/README.en.md).

Verified locally on ROS2 **Lyrical with system Python3.14**, communicating with MuJoCo under Python3.12 via a separate worker process. Do not import these system rclpy binaries into the physics environment. Other ROS distributions have not been tested here.

Actual process tests pass for direct/ROS pause, resume and reset, torque/angle command transport, missing-controller timeout, and 2000-step PID/zero-controller runs with deterministic command replay. Evidence: `results/run_controls`, `results/ros2_bridge`, `results/ros2_pid`. PNG/PDF plots were generated. This tool environment cannot connect to the Ubuntu desktop: command handling is verified, but desktop rendering and mouse interaction require local confirmation.

Historical tests at 4 m/s with a 20 Nm pulse fall with both PID and zero control; an 8 m/s small-disturbance example reduces roll with PID. These examples do not establish a complete stability envelope.

```bash
source /opt/ros/lyrical/setup.bash
python3 tests/check_run_controls.py
python3 ros2/check_ros2_bridge.py
python3 ros2/check_ros2_pid.py
.venv/bin/python tests/check_controller_feasibility.py
```

Obsolete runners, temporary diagnostics and timestep benchmarks were removed; retained checks live in `tests/`. See `docs/cleanup_current.json`. Historical reports may reference removed commands; use this README for current workflows.


## Mirrored PPO training and evaluation

`rl/train_ppo.py` alternates each randomly sampled initial roll/steering pair with its exact left-right mirror in the next episode. This balances initial conditions; it does not enforce policy or action symmetry. Rewards, seven observations, torque control and the physics timestep are unchanged.

Policy selection ranks mean survival time, minimum survival time, then mean reward across six fixed `(roll_deg, steer_deg)` cases: `(1,0), (-1,0), (2,0.5), (-2,-0.5), (1,-0.5), (-1,0.5)`. Assessments retain per-case CSV files, summaries and the mean absolute sum of mirrored early torques over the first 0.2 s. A small torque-pair sum indicates approximate early-response symmetry only, not successful balancing.

Run from the project root:
```bash
.venv/bin/python -u rl/train_ppo.py --steps 10240 --seed 0
.venv/bin/python -u rl/paired_evaluation.py "results/rl/<run>/best/best_model.zip"
```

These six selection cases are not independent generalization tests. Validate other states, speeds and disturbances separately. `label=initial` in `best/metrics.json` means the best saved network is still untrained. The existing `rl/evaluate.py` retains its single-case behavior; use the paired evaluator for the suite.


## Local linear-feedback balance baseline

Run `.venv/bin/python -u rl/check_linear_balance.py` to identify local dynamics, design four/eight-state LQR and test initial roll +/-1 deg on the unchanged nonlinear simulator. Each run creates an independent result directory. `rl/linear_controller.py` provides the verified four-state feedback: roll, roll rate, steering and steering rate in rad/rad/s, updated every 10 ms, limited to +/-10 Nm. It is a local baseline near 4 m/s, with no speed or path regulation; PPO and default controllers are not replaced.

See `results/linear_balance/20261025_231323_981269/report.md`. Initial +/-1 deg, combined +/-2 deg roll/0.5 deg steer and +/-5 Nm, 0.1 s roll pulses all survived 5 s and recovered upright. These are simulation results for specific conditions, not real-vehicle validation or guarantees at other speeds.


### Fixed-gain LQR envelope checks

Run `.venv/bin/python -u rl/check_lqr_envelope.py` for 26 cases: initial 4 m/s and +/-1 deg roll for 20 s; 4 m/s and +/-2, +/-3, +/-5 deg for 10 s; other integer initial speeds from 1 to 10 m/s with +/-1 deg roll for 10 s. Gains are fixed. No external disturbance, speed or path regulation is added. Recovery requires a final continuous interval of at least 1 s with |roll|<0.1 deg and |roll rate|<0.5 deg/s.

Results: `results/lqr_envelope/20261026_075414_550614/`. Both long tests and the listed 4 m/s roll cases recovered. All discrete +/-1 deg cases at initial 2–10 m/s recovered. Initial 1 m/s failed on both sides at about 2.08 s, with actual speed decreasing to about 0.677 m/s. These tests do not guarantee a continuous stability envelope or establish that other gains cannot work at low speed. Physics, tire settings, timestep and controller gains are unchanged.
