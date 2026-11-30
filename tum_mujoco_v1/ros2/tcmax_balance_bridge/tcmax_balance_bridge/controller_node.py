"""Wrap an existing pure-Python control(observation) function in a ROS node."""
import importlib
import math
import sys
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String
from .common import qos,default_model_dir,encode,decode


class ControllerNode(Node):
    def __init__(self):
        super().__init__('tcmax_controller')
        self.declare_parameter('model_dir',default_model_dir())
        self.declare_parameter('controller','ros2_example_controller:control')
        sys.path.insert(0,self.get_parameter('model_dir').value)
        module,name=self.get_parameter('controller').value.split(':',1)
        self.module=importlib.import_module(module)
        self.control=getattr(self.module,name)
        if not callable(self.control):raise ValueError('Controller must be callable.')
        self.publisher=self.create_publisher(String,'balance/command',qos())
        self.create_subscription(String,'balance/state',self._state,qos())
        self.key=None;self.cached=None;self.run_id=None
        self.get_logger().info('Controller ready; computes once per unique simulation state.')

    def _state(self,msg):
        try:
            state=decode(msg.data)
            if state.get('schema')!=1 or state.get('input_mode') not in ['torque','angle']:return
            key=(state['run_id'],state['seq'])
            if key==self.key:
                self.publisher.publish(String(data=self.cached));return
            if self.run_id==state['run_id'] and self.key is not None and state['seq']<self.key[1]:return
            if self.run_id is not None and self.run_id!=state['run_id']:
                reset=getattr(self.module,'reset',None)
                if not callable(reset):
                    self.get_logger().error('New run: stateful controller must supply reset(); restart controller.')
                    return
                reset()
                self.key=None;self.cached=None
            obs=SimpleNamespace(**state['observation'])
            obs.control_dt_s=state['control_dt_s']
            obs.input_mode=state['input_mode']
            value=float(self.control(obs))
            if not math.isfinite(value):raise ValueError('Controller output must be finite.')
            packet={'schema':1,'run_id':state['run_id'],'seq':state['seq'],
                    'mode':state['input_mode'],'value':value}
            self.cached=encode(packet);self.key=key;self.run_id=state['run_id']
            self.publisher.publish(String(data=self.cached))
        except Exception as exc:
            self.get_logger().error(f'Controller failed; no command sent: {exc}')


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=ControllerNode();rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
