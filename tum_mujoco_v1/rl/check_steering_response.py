"""Measure signed steering-torque pulse responses without changing model parameters."""
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from balance_env import BalanceEnv


def main():
    output = ROOT / "results/rl_steering_response"
    output.mkdir(parents=True, exist_ok=True)
    env = BalanceEnv(speed=4.0)
    cases = [("zero", 0.0), ("positive_0p5", 0.5), ("negative_0p5", -0.5),
             ("positive_1p0", 1.0), ("negative_1p0", -1.0)]
    histories = {}
    initial = None
    qpos_initial = None
    qvel_initial = None
    summaries = []

    for name, amplitude in cases:
        obs = env.reset(speed=4.0)
        if initial is None:
            initial = obs.to_dict()
            qpos_initial = env.data.qpos.copy()
            qvel_initial = env.data.qvel.copy()
        else:
            np.testing.assert_array_equal(env.data.qpos, qpos_initial)
            np.testing.assert_array_equal(env.data.qvel, qvel_initial)
        rows = [{**obs.to_dict(), "steering_command": 0.0}]
        reason = "time_limit"
        for i in range(1500):
            # Apply a rectangular pulse from 0.2 s to 0.4 s.
            torque = amplitude if 200 <= i < 400 else 0.0
            obs = env.step(torque)
            assert abs(obs.applied_steering_torque_Nm - torque) < 1e-12
            rows.append({**obs.to_dict(), "steering_command": torque})
            if abs(obs.roll_rad) >= math.radians(30) or obs.body_ground_contacts:
                reason = "fall_threshold"
                break
        with (output / f"{name}.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        histories[name] = rows
        result = {"case": name, "torque_Nm": amplitude, "duration_s": obs.time_s,
                  "reason": reason, "warnings": int(env.data.warning.number.sum())}
        summaries.append(result)
        print(json.dumps(result), flush=True)

    reference = histories["zero"]
    samples = []
    for name, amplitude in cases[1:]:
        rows = histories[name]
        for time_s in [0.21, 0.25, 0.4, 0.6, 1.0, 1.5]:
            index = round(time_s / env.control_dt)
            if index >= min(len(rows), len(reference)):
                continue
            current, baseline = rows[index], reference[index]
            samples.append({"case": name, "torque_Nm": amplitude, "time_s": time_s,
                "roll_deg": math.degrees(current["roll_rad"]),
                "roll_rate_deg_s": math.degrees(current["roll_rate_rad_s"]),
                "steer_deg": math.degrees(current["steer_rad"]),
                "delta_roll_deg": math.degrees(current["roll_rad"] - baseline["roll_rad"]),
                "delta_roll_rate_deg_s": math.degrees(current["roll_rate_rad_s"] - baseline["roll_rate_rad_s"]),
                "delta_steer_deg": math.degrees(current["steer_rad"] - baseline["steer_rad"])})
    manifest = {"initial_observation": initial, "identical_initial_qpos_qvel": True,
        "speed_initial_m_s": 4.0, "pulse_start_s": .2, "pulse_duration_s": .2,
        "physics_dt_s": env.model.opt.timestep, "control_dt_s": env.control_dt,
        "mass_kg": float(env.model.body_mass.sum()), "cases": summaries, "samples": samples,
        "sha256": {name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest()
            for name in ["configs/motorcycle.json", "configs/tire_forces.json",
                         "models/motorcycle_tire_forces.xml", "balance_env.py", "rl/gym_env.py"]},
        "scope": "Open-loop paired pulses at one speed and biased initial state; no reward, policy, model or timestep changes. Same amplitude/time but opposite signs need not yield exactly mirrored responses."}
    (output / "check.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("Results:", output, flush=True)


if __name__ == "__main__":
    main()
