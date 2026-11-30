"""No-motion interface simulator for graph and state-machine verification."""
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from motorcycle_interfaces.msg import (
    SafetyHeartbeat, SafetyState, SpeedCommand, SpeedState, SteeringCommand,
    SupportWheelCommand, SupportWheelStatus,
)


class IntegrationMockNode(Node):
    def __init__(self):
        super().__init__('integration_mock_hardware')
        self.declare_parameter('state_frequency_hz', 100.0)
        self.declare_parameter('speed_frequency_hz', 20.0)
        self.steering = 0.0
        self.speed = 0.0
        self.support = SupportWheelStatus.EXTENDED
        self.heartbeat = SafetyHeartbeat()
        self.last_heartbeat = None
        self.imu_pub = self.create_publisher(
            Imu, 'motorcycle/imu/data', qos_profile_sensor_data)
        self.imu_status_pub = self.create_publisher(
            String, 'motorcycle/imu/attitude_status', 10)
        self.steering_pub = self.create_publisher(
            JointState, 'motorcycle/steering/state', qos_profile_sensor_data)
        self.speed_pub = self.create_publisher(
            SpeedState, 'motorcycle/speed/state', qos_profile_sensor_data)
        self.support_pub = self.create_publisher(
            SupportWheelStatus, 'motorcycle/support_wheel/status', qos_profile_sensor_data)
        self.safety_pub = self.create_publisher(
            SafetyState, 'motorcycle/safety/state', qos_profile_sensor_data)
        self.create_subscription(SafetyHeartbeat, 'motorcycle/safety/heartbeat',
                                 self._heartbeat, 1)
        self.create_subscription(SteeringCommand, 'motorcycle/steering/command',
                                 self._steering, 1)
        self.create_subscription(SpeedCommand, 'motorcycle/speed/command', self._speed, 1)
        self.create_subscription(SupportWheelCommand, 'motorcycle/support_wheel/command',
                                 self._support, 1)
        self.create_timer(1.0 / float(self.get_parameter('state_frequency_hz').value),
                          self._publish_state)
        self.create_timer(1.0 / float(self.get_parameter('speed_frequency_hz').value),
                          self._publish_speed)

    def _heartbeat(self, message):
        self.heartbeat = message
        self.last_heartbeat = time.monotonic()

    def _steering(self, message):
        if message.enabled and not message.emergency_stop:
            self.steering = message.position_rad

    def _speed(self, message):
        self.speed = message.speed_mps if message.enabled and not message.emergency_stop else 0.0

    def _support(self, message):
        if message.command == SupportWheelCommand.DEPLOY:
            self.support = SupportWheelStatus.EXTENDED
        elif message.command == SupportWheelCommand.RETRACT:
            self.support = SupportWheelStatus.RETRACTED

    def _publish_state(self):
        stamp = self.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        imu.orientation.w = 1.0
        imu.orientation_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
        self.imu_pub.publish(imu)
        self.imu_status_pub.publish(String(data='ok'))
        steering = JointState()
        steering.header.stamp = stamp
        steering.name = ['steering_joint']
        steering.position = [self.steering]
        steering.velocity = [0.0]
        self.steering_pub.publish(steering)
        support = SupportWheelStatus()
        support.header.stamp = stamp
        support.state = self.support
        support.ready = True
        self.support_pub.publish(support)
        fresh = self.last_heartbeat is not None and time.monotonic() - self.last_heartbeat < 0.1
        safety = SafetyState()
        safety.header.stamp = stamp
        safety.last_heartbeat_sequence = self.heartbeat.sequence
        safety.watchdog_alive = fresh
        safety.physical_estop_ok = True
        safety.interlocks_healthy = fresh and not self.heartbeat.emergency_stop
        safety.drive_enabled = safety.interlocks_healthy and self.heartbeat.drive_enable
        safety.steering_enabled = safety.interlocks_healthy and self.heartbeat.steering_enable
        safety.support_motion_enabled = (safety.interlocks_healthy
                                         and self.heartbeat.support_wheel_motion_enable)
        safety.emergency_stop_latched = self.heartbeat.emergency_stop
        safety.heartbeat_round_trip_s = -1.0
        self.safety_pub.publish(safety)

    def _publish_speed(self):
        message = SpeedState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.speed_mps = self.speed
        self.speed_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = IntegrationMockNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
