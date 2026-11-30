"""Attach plots/buttons to a running ROS simulation. Physics CSV retains every sample."""
import argparse,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from plot_signals import read_trials

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('csv',type=Path)
    args=parser.parse_args()
    import rclpy
    from std_srvs.srv import SetBool,Trigger
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Button
    rclpy.init();node=rclpy.create_node('tcmax_dashboard')
    pause=node.create_client(SetBool,'/balance/pause');reset=node.create_client(Trigger,'/balance/reset')
    fig,axs=plt.subplots(3,1,sharex=True,figsize=(10,8));fig.subplots_adjust(bottom=.18)
    lines=[]
    for ax,label in zip(axs,['Roll angle (deg)','Steering angle (deg)','Actual steering torque (Nm)']):
        line,=ax.plot([],[]);lines.append(line);ax.set_ylabel(label);ax.grid(alpha=.25)
    fig.suptitle('Recorded Roll Angle, Steering Angle and Steering Torque')
    axs[-1].set_xlabel('Simulation time (s)');status=fig.text(.1,.11,'Waiting for ROS simulation and CSV…')
    def action(value):
        client=reset if value=='reset' else pause
        if not client.service_is_ready():status.set_text('Service unavailable: start ROS simulation first.');return
        request=Trigger.Request() if value=='reset' else SetBool.Request(data=value=='pause')
        future=client.call_async(request)
        def done(f):
            try:status.set_text(f.result().message)
            except Exception as exc:status.set_text(str(exc))
        future.add_done_callback(done)
    buttons=[]
    for x,label,value in [(0.13,'Pause','pause'),(.38,'Resume','resume'),(.63,'Restart test','reset')]:
        button=Button(fig.add_axes([x,.025,.22,.055]),label)
        button.on_clicked(lambda event,v=value:action(v));buttons.append(button)
    def refresh(frame):
        for _ in range(8):rclpy.spin_once(node,timeout_sec=0.)
        try:groups=read_trials(args.csv)
        except OSError:groups={}
        if groups:
            trial=max(groups);rows=groups[trial];rows=rows[::max(1,len(rows)//2500)]
            for ax,line,index,factor in zip(axs,lines,[1,2,3],[180/math.pi,180/math.pi,1]):
                line.set_data([r[0] for r in rows],[r[index]*factor for r in rows]);ax.relim();ax.autoscale_view()
            fig.suptitle('Recorded Roll Angle, Steering Angle and Steering Torque')
    animation=FuncAnimation(fig,refresh,interval=200,cache_frame_data=False)
    try:plt.show()
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
