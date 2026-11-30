import json
import math
import time
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from motorcycle_interfaces.msg import SafetyState, SpeedState, SteeringCommand

from .lqi_runtime import BalanceLQI


def quaternion_to_roll(q):
    values = (q.x, q.y, q.z, q.w)
    norm = math.sqrt(sum(value * value for value in values))
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('Invalid IMU orientation quaternion')
    x, y, z, w = (value / norm for value in values)
    return math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))


class BalanceControllerNode(Node):
    def __init__(self):
        super().__init__('balance_controller')
        defaults = dict(
            control_frequency_hz=100.0,
            imu_timeout_s=0.05,
            steering_timeout_s=0.05,
            speed_timeout_s=0.15,
            safety_timeout_s=0.10,
            imu_roll_sign=1.0,
            imu_roll_rate_sign=1.0,
            require_orientation_covariance=True,
            imu_topic='motorcycle/imu/data',
            steering_state_topic='motorcycle/steering/state',
            speed_topic='motorcycle/speed/state',
            safety_state_topic='motorcycle/safety/state',
            mode_topic='motorcycle/supervisor/mode',
            steering_command_topic='motorcycle/steering/command',
            telemetry_topic='motorcycle/balance/telemetry',
            lqi_config_file=str(Path(get_package_share_directory('bike_control')) / 'config' /
                                'lqi_simulation_source.json'),
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value
        frequency = float(get('control_frequency_hz'))
        if not math.isfinite(frequency) or not 20.0 <= frequency <= 500.0:
            raise ValueError('control_frequency_hz must be 20..500 Hz')
        self.period = 1.0 / frequency
        self.timeouts = {name: float(get(f'{name}_timeout_s'))
                         for name in ('imu', 'steering', 'speed', 'safety')}
        if not all(math.isfinite(value) and value > self.period
                   for value in self.timeouts.values()):
            raise ValueError('All input timeouts must exceed one control period')
        self.roll_sign = float(get('imu_roll_sign'))
        self.rate_sign = float(get('imu_roll_rate_sign'))
        self.require_orientation_covariance = bool(get('require_orientation_covariance'))
        if self.roll_sign not in (-1.0, 1.0) or self.rate_sign not in (-1.0, 1.0):
            raise ValueError('IMU signs must be +1 or -1')
        config = json.loads(Path(str(get('lqi_config_file'))).read_text())
        config['path_hold'] = dict(config.get('path_hold') or {}, enabled=False)
        self.controller = BalanceLQI(config)
        self.latest = {}
        self.received = {}
        self.mode = 'IDLE'
        self.sequence = 0
        self.last_tick = time.monotonic()

        self.create_subscription(Imu, str(get('imu_topic')), self._imu, qos_profile_sensor_data)
        self.create_subscription(JointState, str(get('steering_state_topic')),
                                 self._steering, qos_profile_sensor_data)
        self.create_subscription(SpeedState, str(get('speed_topic')), self._speed,
                                 qos_profile_sensor_data)
        self.create_subscription(SafetyState, str(get('safety_state_topic')), self._safety,
                                 qos_profile_sensor_data)
        self.create_subscription(String, str(get('mode_topic')), self._mode, 10)
        self.command_pub = self.create_publisher(
            SteeringCommand, str(get('steering_command_topic')), 1)
        self.telemetry_pub = self.create_publisher(
            Float64MultiArray, str(get('telemetry_topic')), 10)
        self.create_timer(self.period, self._tick)

    def _store(self, name, message):
        self.latest[name] = message
        self.received[name] = time.monotonic()

    def _imu(self, message): self._store('imu', message)
    def _steering(self, message): self._store('steering', message)
    def _speed(self, message): self._store('speed', message)
    def _safety(self, message): self._store('safety', message)
    def _mode(self, message): self.mode = message.data

    def _fresh(self, now):
        return all(name in self.received and now - self.received[name] <= timeout
                   for name, timeout in self.timeouts.items())

    @staticmethod
    def _steering_position(message):
        if 'steering_joint' not in message.name:
            raise ValueError('steering_joint is absent from JointState')
        index = message.name.index('steering_joint')
        if index >= len(message.position):
            raise ValueError('JointState position is incomplete')
        return float(message.position[index])

    def _publish_disabled(self, emergency_stop=False):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        message = SteeringCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence = self.sequence
        message.enabled = False
        message.emergency_stop = emergency_stop
        message.position_rad = 0.0
        self.command_pub.publish(message)

    def _tick(self):
        now = time.monotonic()
        dt = now - self.last_tick
        self.last_tick = now
        if not self._fresh(now):
            self.controller.reset()
            self._publish_disabled()
            return
        try:
            steering = self._steering_position(self.latest['steering'])
        except (ValueError, IndexError) as exc:
            self.get_logger().error(f'Steering state rejected: {exc}', throttle_duration_sec=1.0)
            self.controller.reset()
            self._publish_disabled()
            return
        safety = self.latest['safety']
        emergency = safety.emergency_stop_latched or not safety.physical_estop_ok
        if (self.mode not in ('BALANCING', 'LANDING') or emergency or not safety.watchdog_alive
                or not safety.interlocks_healthy or not safety.steering_enabled):
            self.controller.reset(steering)
            self._publish_disabled(emergency)
            return
        imu = self.latest['imu']
        try:
            if imu.orientation_covariance[0] == -1.0:
                raise ValueError('IMU orientation is unavailable')
            if self.require_orientation_covariance and imu.orientation_covariance[0] <= 0.0:
                raise ValueError('IMU orientation covariance is unknown')
            roll = self.roll_sign * quaternion_to_roll(imu.orientation)
            roll_rate = self.rate_sign * float(imu.angular_velocity.x)
            speed = float(self.latest['speed'].speed_mps)
            target = self.controller.step(roll, roll_rate, steering, speed, dt)
        except (ValueError, IndexError) as exc:
            self.get_logger().error(f'Balance input rejected: {exc}', throttle_duration_sec=1.0)
            self.controller.reset(steering)
            self._publish_disabled()
            return
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        command = SteeringCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.sequence = self.sequence
        command.enabled = True
        command.position_rad = target
        self.command_pub.publish(command)
        latest = self.controller.latest
        self.telemetry_pub.publish(Float64MultiArray(data=[
            roll, roll_rate, steering, speed, target,
            latest.get('raw_rate', 0.0), latest.get('limited_rate', 0.0),
            latest.get('integral', 0.0),
        ]))


def main(args=None):
    rclpy.init(args=args)
    node = BalanceControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
