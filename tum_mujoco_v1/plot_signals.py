"""Plot roll, steering angle and actual steering torque from direct or ROS CSV."""
import argparse,csv,math
from pathlib import Path


def read_trials(path):
    groups={}
    with Path(path).open() as stream:
        for row in csv.DictReader(stream):
            try:
                trial=int(row.get('trial_id',0))
                sample=[float(row[k]) for k in ['time_s','roll_rad','steer_rad','applied_steering_torque_Nm']]
            except (ValueError,KeyError,TypeError):continue
            if all(math.isfinite(v) for v in sample):groups.setdefault(trial,[]).append(sample)
    return groups


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    groups=read_trials(args.csv)
    if not groups:raise ValueError('No valid samples found.')
    fig,axs=plt.subplots(3,1,sharex=True,figsize=(10,8))
    for trial,rows in groups.items():
        for ax,index,factor in zip(axs,[1,2,3],[180/math.pi,180/math.pi,1]):
            ax.plot([r[0] for r in rows],[r[index]*factor for r in rows],label=f'Trial {trial}')
    for ax,label in zip(axs,['Roll angle (deg)','Steering angle (deg)','Actual steering torque (Nm)']):
        ax.set_ylabel(label);ax.grid(alpha=.25);ax.legend()
    axs[-1].set_xlabel('Simulation time (s)')
    fig.suptitle('Recorded Roll Angle, Steering Angle and Steering Torque');fig.tight_layout()
    output=args.output or args.csv.with_suffix('.png');output.parent.mkdir(parents=True,exist_ok=True)
    fig.savefig(output,dpi=160);fig.savefig(output.with_suffix('.pdf'));plt.close(fig)
    print(output)


if __name__=='__main__':main()
