"""Compare a saved PPO policy against zero steering torque."""
import argparse
import csv
import json
from pathlib import Path
from datetime import datetime

import numpy as np
from stable_baselines3 import PPO

from gym_env import MotorcycleEnv


def evaluate(env, policy, name, output):
    observation, info = env.reset(seed=123)
    rows = [dict(info)]
    total_reward = 0.0

    while True:
        if policy is None:
            action = np.zeros(1, dtype=np.float32)
        else:
            action, _ = policy.predict(
                observation,
                deterministic=True,
            )

        observation, reward, terminated, truncated, info = (
            env.step(action)
        )

        rows.append(dict(info))
        total_reward += reward

        if terminated or truncated:
            break

    # Use all keys because reset and step info may differ.
    fields = sorted({key for row in rows for key in row})

    with (output / f"{name}.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)

    result = {
        "controller": name,
        "duration_s": info["time_s"],
        "reason": info["termination_reason"],
        "max_abs_roll_deg": max(
            abs(float(np.degrees(row["roll_rad"])))
            for row in rows
        ),
        "max_abs_torque_Nm": max(
            abs(row["applied_steering_torque_Nm"])
            for row in rows
        ),
        "reward": total_reward,
    }

    print(json.dumps(result, indent=2), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", type=Path)
    parser.add_argument("--output", type=Path, help="Directory for evaluation results.")
    args = parser.parse_args()

    model_path = args.model.resolve()
    if not model_path.is_file():
        parser.error(f"Policy file not found: {model_path}")
    # Checkpoints and best policies live below the run configuration.
    config_path = next(
        (parent / "config.json" for parent in model_path.parents
         if (parent / "config.json").is_file()), None
    )
    if config_path is None:
        parser.error("No config.json found in the policy's parent directories.")
    config = json.loads(config_path.read_text())
    output = args.output or (
        config_path.parent / "evaluation" /
        (model_path.stem + "_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    )
    output.mkdir(parents=True, exist_ok=True)
    print("Evaluation output:", output, flush=True)

    if config.get("initialization_version") != "upright_preparation_v2":
        print("Legacy policy: evaluating with the current upright initialization; "
              "historical trajectories will not be reproduced.", flush=True)
    print("Loading policy and initializing physics...", flush=True)
    policy = PPO.load(str(model_path), device="cpu")
    env = MotorcycleEnv(
        speed=config["speed"],
        duration=config["duration"],
        initial_roll_deg=config.get("initial_roll_deg", 2.0),
        initial_steer_deg=config.get("initial_steer_deg", 0.5),
    )

    try:
        results = [
            evaluate(env, None, "zero", output),
            evaluate(env, policy, "ppo", output),
        ]
        (output / "summary.json").write_text(
            json.dumps(results, indent=2) + "\n"
        )
    finally:
        env.close()


if __name__ == "__main__":
    main()