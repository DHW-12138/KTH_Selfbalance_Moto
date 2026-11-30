"""3D viewer + live signal plots with Pause / Resume / Restart buttons.

Run with the system Python (matplotlib). Physics stays in the existing .venv.
"""
import argparse,csv,json,os,subprocess,time
from pathlib import Path
from plot_signals import read_trials

ROOT=Path(__file__).resolve().parent
# Gain-scheduled LQI panels: (CSV columns, labels, scale) per axis.
LQI_PANELS=[(['roll_rad','lqi_phi_ref_rad'],['roll','phi_ref'],'Roll (deg)',57.29577951308232),
            (['steer_rad','lqi_angle_command_rad'],['steer','servo target'],'Steering (deg)',57.29577951308232),
            (['applied_steering_torque_Nm'],['servo torque'],'Torque (Nm)',1.),
            (['lqi_u_raw_rad_s','lqi_u_cmd_rad_s'],['u_raw','u_cmd'],'Steer rate cmd (rad/s)',1.),
            (['y_m'],['lateral offset'],'Lateral offset y (m)',1.),
            (['yaw_rad'],['heading'],'Heading (deg)',57.29577951308232)]


def read_lqi(path):
    """Latest trial of an LQI CSV as {column: [values]} with time_s."""
    columns={k for panel in LQI_PANELS for k in panel[0]}|{'time_s'}
    trials={}
    with Path(path).open() as stream:
        for row in csv.DictReader(stream):
            try:values={k:float(row[k]) for k in columns};trial=int(row.get('trial_id',0))
            except (ValueError,KeyError,TypeError):continue
            data=trials.setdefault(trial,{k:[] for k in columns})
            for k in columns:data[k].append(values[k])
    return trials[max(trials)] if trials else {}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--speed',type=float,default=4.)
    parser.add_argument('--duration',type=float,default=10.)
    parser.add_argument('--roll-torque',type=float,default=20.)
    parser.add_argument('--controller',default='roll_pid_controller:control')
    parser.add_argument('--no-controller',action='store_true')
    parser.add_argument('--input-mode',choices=['torque','angle'],default='torque')
    parser.add_argument('--lqi',action='store_true',help='Gain-scheduled LQI (angle mode) with LQI signal panels.')
    parser.add_argument('--no-3d',action='store_true',help='Show plots/buttons only.')
    parser.add_argument('--output',type=Path,default=ROOT/'results/runs/dashboard.csv')
    args=parser.parse_args()
    if args.lqi:
        args.controller='lqi.controller:control';args.input_mode='angle'
        if args.roll_torque==20.:args.roll_torque=0.
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Button
    import math
    args.output=args.output.resolve();args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.unlink(missing_ok=True)  # Avoid displaying a previous run before startup.
    command=[str(ROOT/'.venv/bin/python'),'-u',str(ROOT/'run_balance.py'),
             '--stdin-controls','--hold','--speed',str(args.speed),'--duration',str(args.duration),
             '--roll-torque',str(args.roll_torque),'--input-mode',args.input_mode,'--output',str(args.output)]
    if args.lqi:  # servo torque limit the LQI was tuned for
        limit=json.loads((ROOT/'configs/lqi.json').read_text()).get('servo_torque_limit_Nm')
        if limit:command+=['--torque-limit',str(limit)]
    if not args.no_controller:command+=['--controller',args.controller]
    if args.no_3d:command+=['--headless']
    log=args.output.with_suffix('.log').open('w')
    process=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=log,stderr=subprocess.STDOUT,text=True)
    panels=LQI_PANELS if args.lqi else [(None,None,label,None) for label in ['Roll angle (deg)','Steering angle (deg)','Actual steering torque (Nm)']]
    fig,axs=plt.subplots(len(panels),1,sharex=True,figsize=(10,3+1.7*len(panels)))
    fig.subplots_adjust(bottom=.17 if not args.lqi else .12,top=.92,hspace=.3)
    lines=[];lqi_lines=[]
    for ax,(keys,names,label,_) in zip(axs,panels):
        if keys:
            group=[ax.plot([],[],lw=1.4,label=name)[0] for name in names];lqi_lines.append(group);lines+=group
            ax.legend(loc='upper right',fontsize=8)
        else:
            line,=ax.plot([],[],lw=1.6);lines.append(line)
        ax.set_ylabel(label);ax.grid(alpha=.25)
    axs[-1].set_xlabel('Simulation time (s)')
    title=fig.suptitle('Recorded Roll Angle, Steering Angle and Steering Torque')
    status=fig.text(.1,.11,'Click a button, or focus the 3D window: Space = pause, R = restart.',fontsize=9)
    buttons=[]
    def action(value):
        if process.poll() is not None:
            status.set_text('Physics exited. See '+str(args.output.with_suffix('.log')));return
        try:
            process.stdin.write(json.dumps({'action':value})+'\n');process.stdin.flush()
            status.set_text({'pause':'Pause requested','resume':'Resume requested','reset':'Restart requested: vehicle + controller + disturbance reset'}[value])
        except BrokenPipeError:status.set_text('Physics process exited.')
    for x,label,value in [(0.13,'Pause','pause'),(.38,'Resume','resume'),(.63,'Restart test','reset')]:
        button=Button(fig.add_axes([x,.025,.22,.055]),label)
        button.on_clicked(lambda event,v=value:action(v));buttons.append(button)
    def refresh(frame):
        if args.lqi and args.output.exists():
            try:data=read_lqi(args.output)
            except OSError:data={}
            if data:
                stride=max(1,len(data['time_s'])//2500);time_s=data['time_s'][::stride]
                for ax,group,(keys,_,_,scale) in zip(axs,lqi_lines,LQI_PANELS):
                    for line,key in zip(group,keys):
                        factor=scale
                        line.set_data(time_s,[v*factor for v in data[key][::stride]])
                    ax.relim();ax.autoscale_view()
                title.set_text('Gain-scheduled LQI: roll/reference, servo, rate command, integral')
        elif args.output.exists():
            try:groups=read_trials(args.output)
            except OSError:groups={}
            if groups:
                trial=max(groups);rows=groups[trial]
                # Keep plot update size bounded without affecting logged 1ms data.
                stride=max(1,len(rows)//2500);rows=rows[::stride]
                for ax,line,index,factor in zip(axs,lines,[1,2,3],[180/math.pi,180/math.pi,1]):
                    line.set_data([r[0] for r in rows],[r[index]*factor for r in rows]);ax.relim();ax.autoscale_view()
                title.set_text('Recorded Roll Angle, Steering Angle and Steering Torque')
        if process.poll() is not None:status.set_text('Physics finished/exited. Close this panel; see the .log for details.')
        return lines
    animation=FuncAnimation(fig,refresh,interval=200,cache_frame_data=False)
    try:plt.show()
    finally:
        if process.poll() is None:
            try:process.stdin.write('{"action":"stop"}\n');process.stdin.flush();process.wait(timeout=5)
            except (OSError,subprocess.TimeoutExpired):process.terminate();process.wait(timeout=5)
        log.close()
    if args.output.exists():
        print('Recorded:',args.output,'; export plots with python3 plot_signals.py',args.output)


if __name__=='__main__':main()
