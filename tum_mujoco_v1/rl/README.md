# PPO training workflow

## Initialization version: upright_preparation_v2

The current base reset prepares suspension in a temporary upright model and releases all preparation constraints before the controlled episode. The runtime XML and physical parameters are unchanged. RL resets now draw roll uniformly from +/-2 deg and steering from +/-0.5 deg, using Gymnasium's seeded generator. Height and pitch are adjusted to preserve both wheel-ground gaps. Initial angular/suspension velocities are zero; wheel speeds use the existing speed/radius mapping. No full hidden tire state was added to the seven policy observations.

```bash
.venv/bin/python -u rl/check_env.py
.venv/bin/python -u rl/check_reset_v2.py
```

Training accepts `--initial-roll-deg` and `--initial-steer-deg` and records these ranges plus initialization_version in config.json. Set both ranges to0 only for the exact-symmetry diagnostic. Explicit reset options use `roll_deg` and `steer_deg`. Evaluation uses one seed123, so it still is not a robustness test. Configurations predating this reset version trigger a warning; historical biased trajectories cannot be reproduced with the new reset. Future checkpoint reviews create timestamped directories to preserve historical reports.

No training was run after this initialization revision. The preceding reduced-exploration pilot used the old biased reset. Do not interpret its survival time as a current baseline or directly attribute later changes to learning.

All scripts use the existing physics model. The reward remains `positive_survival_v2`; observations, action limits and physical parameters are unchanged by this training-script revision.

## Current experiment settings

- CPU PPO with a 64/64 MLP, one training environment and one separate evaluation environment.
- Initial normalized-action standard deviation: `exp(-1.5) = 0.2231`, approximately2.23 Nm before clipping. This is an initial value; PPO can learn a different standard deviation.
- Policy actions remain bounded to +/-10 Nm; 10 ms policy period,1 ms simulator control period,50 us physics step.
- Evaluate deterministically before learning, every1024 collected policy steps, and again after final parameter updates.
- Select `best/best_model.zip` by survival time first and return as a tie-breaker. The best policy may be the untrained initial policy if learning regresses; inspect `best/metrics.json`.
- Evaluation uses one deterministic seeded draw from the current symmetric initial-angle distribution at4m/s. This is a regression check, not evidence of robustness or generalization.

## Commands

Run from the model directory:

```bash
.venv/bin/python -u rl/train_ppo.py --steps 2048 --log-std-init -1.5 --eval-freq 1024
```

Each experiment creates a unique directory under `results/rl/`, including config.json, source_hashes.json, baseline/, assessments/, evaluation_history.json, best/, checkpoints/, final.zip, monitor.csv and progress.csv. An interrupted run saves interrupted.zip.

PPO collects complete512-step rollouts; requested counts may be rounded up. Evaluations add wall-clock time. Periodic checkpoints/evaluations occur during collection and can differ from final.zip at the same reported step count; final.zip includes the last optimizer update.

Evaluate best/final/checkpoint files with the same interface:

```bash
.venv/bin/python -u rl/evaluate.py results/rl/RUN/best/best_model.zip
.venv/bin/python -u rl/evaluate.py results/rl/RUN/final.zip
.venv/bin/python -u rl/review_checkpoints.py results/rl/RUN
```

Replace RUN with the actual directory. evaluate.py searches parent directories for config.json, checks that the policy exists, and creates a timestamped evaluation directory by default. `--output PATH` explicitly selects another output directory. Existing evaluation records are not overwritten by default.

## Interpreting results

Compare each trained policy against both zero torque and the untrained initial policy. Look at survival time, tilt/rate traces, torque saturation and oscillation. Do not call a policy successful just because its return increased, or because best_model.zip exists. Longer-horizon tests, symmetric initial-state variation, more complete observations and model/actuator uncertainty remain necessary before formal training and transfer.

The preceding high-exploration run20261025_215047_662368 had no saved checkpoint outperforming the zero controller: zero2.614s, best saved checkpoint1.908s, final0.609s. Evidence is in that run's checkpoint_review/ directory.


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
