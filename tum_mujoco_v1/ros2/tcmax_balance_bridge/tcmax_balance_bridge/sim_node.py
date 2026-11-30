"""ROS bridge: one accepted command per simulated control period."""
import csv
import json
import queue
import subprocess
import threading
import time
import uuid
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.clock import Clock,ClockType
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from .common import qos,default_model_dir,encode,decode,valid_command


class SimNode(Node):
    def __init__(self):
        super().__init__('tcmax_sim')
        defaults={'model_dir':default_model_dir(),'physics_python':'','speed':8.,
                  'control_dt':.001,'torque_limit':10.,'angle_kp':5000.,'angle_kd':50.,
                  'input_mode':'torque','duration':10.,'command_timeout':5.,'output':'',
                  'roll_pulse_Nm':0.,'pulse_start_s':.5,'pulse_duration_s':.2,'viewer':False,'hold':False}
        for key,value in defaults.items():self.declare_parameter(key,value)
        cfg={key:self.get_parameter(key).value for key in defaults}
        if cfg['input_mode'] not in ['torque','angle']:raise ValueError('input_mode must be torque or angle.')
        if cfg['pulse_start_s']<0 or cfg['pulse_duration_s']<=0:raise ValueError('Invalid disturbance timing.')
        if cfg['duration']<=0 or cfg['command_timeout']<=0:raise ValueError('duration and command_timeout must be positive.')
        model=Path(cfg['model_dir']).resolve()
        worker=model/'ros2/physics_worker.py'
        python=cfg['physics_python'] or str(model/'.venv/bin/python')
        if not worker.exists():raise ValueError('Set model_dir to the directory containing balance_env.py.')
        out=Path(cfg['output']) if cfg['output'] else model/'results/ros2_bridge/trajectory.csv'
        out.parent.mkdir(parents=True,exist_ok=True)
        self.error_stream=(out.parent/'physics_worker.log').open('w')
        self.process=subprocess.Popen([python,'-u',str(worker)],stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE,stderr=self.error_stream,text=True,bufsize=1)
        self.messages=queue.Queue()
        self.reader=threading.Thread(target=self._read_worker,daemon=True)
        self.reader.start()
        self.process.stdin.write(encode(cfg)+'\n');self.process.stdin.flush()
        try:
            reply=self.messages.get(timeout=30)
            if 'error' in reply:raise RuntimeError(reply['error'])
            self.observation=reply['observation']
        except Exception:
            self.process.terminate();self.process.wait(timeout=5);self.error_stream.close()
            raise
        self.paused=False;self.reset_requested=False;self.resetting=False;self.finished=False;self.trial_id=0;self.hold=cfg["hold"]
        self.mode=cfg['input_mode'];self.duration=cfg['duration'];self.timeout=cfg['command_timeout']
        self.run_id=str(uuid.uuid4());self.seq=0;self.pending=False;self.done=False;self.failure=None
        self.command=None;self.last_received=time.monotonic();self.last_publish=0.;self.wait_since=time.monotonic()
        self.publisher=self.create_publisher(String,'balance/state',qos())
        self.create_subscription(String,'balance/command',self._command,qos())
        self.create_service(SetBool,'balance/pause',self._pause)
        self.create_service(Trigger,'balance/reset',self._reset)
        self.clock_pub=self.create_publisher(ClockMsg,'/clock',qos())
        self.stream=out.open('w',newline='')
        self.writer=csv.DictWriter(self.stream,fieldnames=list(self.observation)+['seq','input_mode','steering_command','trial_id'])
        self.writer.writeheader()
        self.writer.writerow({**self.observation,'seq':0,'input_mode':self.mode,'steering_command':0.,'trial_id':self.trial_id})
        self.stream.flush()
        self.output=out
        self.timer=self.create_timer(.001,self._tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info('Ready: 1ms simulated control period, 50us physics; lockstep ROS commands, no real-time guarantee.')

    def _pause(self,request,response):
        if self.finished and not request.data:
            response.success=False;response.message='Test finished: use Restart/reset to repeat.'
            return response
        self.paused=bool(request.data)
        self.wait_since=time.monotonic()
        response.success=True;response.message='Paused' if self.paused else 'Running'
        return response

    def _reset(self,request,response):
        self.reset_requested=True
        response.success=True;response.message='Reset queued; PID reset will follow new run ID.'
        return response

    def _worker_event(self,event):
        if event=='reset':self.reset_requested=True
        elif event=='toggle_pause':self.paused=not self.paused;self.wait_since=time.monotonic()
        elif event=='close':self.done=True

    def _read_worker(self):
        try:
            for line in self.process.stdout:self.messages.put(decode(line))
            self.messages.put({'error':'Physics worker exited.'})
        except Exception as exc:self.messages.put({'error':str(exc)})

    def _command(self,msg):
        try:packet=decode(msg.data)
        except (ValueError,TypeError):return
        if self.pending or self.command is not None:return
        if valid_command(packet,self.run_id,self.seq,self.mode):
            if self.mode=='angle' and abs(packet['value'])>.65:
                self._fail('Angle command is outside +/-0.65 rad.');return
            self.command=float(packet['value']);self.last_received=time.monotonic()

    def _fail(self,message):
        self.failure=message;self.done=True;self.timer.cancel()
        self.get_logger().error(message)

    def _publish(self):
        packet={'schema':1,'run_id':self.run_id,'seq':self.seq,'input_mode':self.mode,
                'control_dt_s':float(self.get_parameter('control_dt').value),'observation':self.observation,'trial_id':self.trial_id,'paused':self.paused,'finished':self.finished}
        stamp=ClockMsg();ns=round(self.observation['time_s']*1e9)
        stamp.clock.sec=ns//1000000000;stamp.clock.nanosec=ns%1000000000
        self.clock_pub.publish(stamp)
        self.publisher.publish(String(data=encode(packet)))
        self.last_publish=time.monotonic()

    def _tick(self):
        if self.done:return
        now=time.monotonic()
        try:reply=self.messages.get_nowait()
        except queue.Empty:reply=None
        if reply is not None:
            if 'event' in reply:
                self._worker_event(reply['event']);return
            if 'error' in reply:self._fail(reply['error']);return
            self.observation=reply['observation'];self.pending=False
            if self.resetting:
                self.run_id=str(uuid.uuid4());self.seq=0;self.trial_id+=1
                self.resetting=False;self.paused=False;self.finished=False;self.command=None
                self.last_command=0.
            else:self.seq+=1
            self.writer.writerow({**self.observation,'seq':self.seq,'input_mode':self.mode,
                                  'steering_command':self.last_command,'trial_id':self.trial_id})
            self.stream.flush();self.wait_since=now
            if self.observation['time_s']>=self.duration-1e-10:
                if self.hold:self.finished=True;self.paused=True;self.command=None
                else:self.done=True;self.timer.cancel();return
            self._publish()
        if self.pending:
            if now-self.wait_since>30:self._fail('Physics worker response timed out.')
            return
        if self.reset_requested:
            self.reset_requested=False;self.resetting=True;self.pending=True;self.command=None
            self.wait_since=now
            try:
                self.process.stdin.write(encode({'mode':'reset'})+'\n');self.process.stdin.flush()
            except (BrokenPipeError,OSError) as exc:self._fail(str(exc))
            return
        if self.paused or self.finished:
            if now-self.last_publish>.02:self._publish()
            return
        if self.command is not None:
            self.last_command=self.command;self.command=None;self.pending=True;self.wait_since=now
            try:
                self.process.stdin.write(encode({'mode':self.mode,'value':self.last_command})+'\n')
                self.process.stdin.flush()
            except (BrokenPipeError,OSError) as exc:self._fail(str(exc))
        elif now-self.wait_since>self.timeout:
            self._fail('No matching controller command: simulation paused and stopped; no stale command reused.')
        elif now-self.last_publish>.02:self._publish()

    def close(self):
        self.stream.close()
        self.process.stdin.close()
        try:self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=5)
        self.error_stream.close()
        summary={'run_id':self.run_id,'steps':self.seq,'simulation_time_s':self.observation['time_s'],
                 'trial_count':self.trial_id+1,
                 'input_mode':self.mode,'failure':self.failure,'physics_dt_s':.00005,
                 'control_dt_s':self.get_parameter('control_dt').value}
        self.output.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2))


def main(args=None):
    rclpy.init(args=args);node=None
    try:
        node=SimNode()
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.05)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    if node is not None and node.failure:raise SystemExit(1)


if __name__=='__main__':main()
