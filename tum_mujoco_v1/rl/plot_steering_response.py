"""Plot absolute and baseline-subtracted steering pulse responses."""
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / "results/rl_steering_response"
CASES = {"zero": "Zero torque", "positive_0p5": "+0.5 Nm pulse",
         "negative_0p5": "-0.5 Nm pulse", "positive_1p0": "+1 Nm pulse",
         "negative_1p0": "-1 Nm pulse"}
FIELDS = [("roll_rad", "Roll angle (deg)", 180/math.pi),
          ("roll_rate_rad_s", "Roll rate (deg/s)", 180/math.pi),
          ("steer_rad", "Steering angle (deg)", 180/math.pi),
          ("applied_steering_torque_Nm", "Steering torque (Nm)", 1)]


def main():
    data = {}
    for name in CASES:
        with (OUTPUT/f"{name}.csv").open() as stream:
            data[name] = [{key: float(value) for key, value in row.items()}
                          for row in csv.DictReader(stream)]
    for relative in [False, True]:
        fields = FIELDS[:3] if relative else FIELDS
        fig, axes = plt.subplots(len(fields), 1, sharex=True, figsize=(11, 10))
        for name, label in CASES.items():
            if relative and name == "zero":
                continue
            rows = data[name]
            if relative:
                rows = rows[:min(len(rows), len(data["zero"]))]
            for ax, (field, ylabel, factor) in zip(axes, fields):
                values = [factor*(row[field] - (data["zero"][i][field] if relative else 0.))
                          for i, row in enumerate(rows)]
                ax.plot([row["time_s"] for row in rows], values, label=label)
                ax.set_ylabel(("Delta " if relative else "") + ylabel)
        for ax in axes:
            ax.axvspan(.2, .4, color="orange", alpha=.15)
            ax.axhline(0, color="gray", lw=.7)
            ax.grid(alpha=.25)
        axes[0].legend(ncol=3, fontsize=9)
        axes[-1].set_xlabel("Simulation time (s)")
        fig.suptitle("Steering pulse response" + (" relative to zero torque" if relative else "") + " | initial speed 4 m/s")
        fig.tight_layout(rect=(0, 0, 1, .97))
        stem = "response_delta" if relative else "response"
        fig.savefig(OUTPUT/f"{stem}.png", dpi=150)
        fig.savefig(OUTPUT/f"{stem}.pdf")
        plt.close(fig)
    print("Saved plots:", OUTPUT, flush=True)


if __name__ == "__main__":
    main()
