from enum import IntEnum
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from motorcycle_interfaces.msg import (
    SafetyHeartbeat, SafetyState, SpeedCommand, SpeedState,
    SupportWheelCommand, SupportWheelStatus,
)

from bike_control.balance_controller_node import quaternion_to_roll


class Mode(IntEnum):
    IDLE = SafetyHeartbeat.MODE_IDLE
    SUPPORTED = SafetyHeartbeat.MODE_SUPPORTED
    ARMING = SafetyHeartbeat.MODE_ARMING
    BALANCING = SafetyHeartbeat.MODE_BALANCING
    LANDING = SafetyHeartbeat.MODE_LANDING
    FAULT = SafetyHeartbeat.MODE_FAULT


class SupervisorNode(Node):
    def __init__(self):
        super().__init__('motorcycle_supervisor')
        defaults = dict(
            supervisor_frequency_hz=100.0,
            heartbeat_frequency_hz=50.0,
            drive_command_frequency_hz=20.0,
            support_command_frequency_hz=10.0,
            target_speed_mps=1.5,
            balance_entry_speed_mps=1.5,
            support_deploy_max_speed_mps=0.5,
            arm_max_abs_roll_rad=0.0872665,
            require_orientation_covariance=True,
            sensor_timeout_s=0.20,
            safety_timeout_s=0.10,
            imu_topic='motorcycle/imu/data',
            imu_status_topic='motorcycle/imu/attitude_status',
            steering_state_topic='motorcycle/steering/state',
            speed_topic='motorcycle/speed/state',
            support_state_topic='motorcycle/support_wheel/status',
            safety_state_topic='motorcycle/safety/state',
            mode_topic='motorcycle/supervisor/mode',
            heartbeat_topic='motorcycle/safety/heartbeat',
            speed_command_topic='motorcycle/speed/command',
            support_command_topic='motorcycle/support_wheel/command',
        )
        for name, value in defaults.items(): self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value
        self.target_speed = float(get('target_speed_mps'))
        self.entry_speed = float(get('balance_entry_speed_mps'))
        self.deploy_speed = float(get('support_deploy_max_speed_mps'))
        self.arm_roll = float(get('arm_max_abs_roll_rad'))
        self.sensor_timeout = float(get('sensor_timeout_s'))
        self.safety_timeout = float(get('safety_timeout_s'))
        self.require_orientation_covariance = bool(get('require_orientation_covariance'))
        numeric = (self.target_speed, self.entry_speed, self.deploy_speed,
                   self.arm_roll, self.sensor_timeout, self.safety_timeout)
        if not all(math.isfinite(v) and v > 0 for v in numeric):
            raise ValueError('Supervisor limits and timeouts must be finite and positive')

        self.mode = Mode.IDLE
        self.latest = {}
        self.received = {}
        self.sequence = 0
        self.estop_requested = False
        self.reset_until = 0.0

        self.create_subscription(Imu, str(get('imu_topic')), self._imu, qos_profile_sensor_data)
        self.create_subscription(String, str(get('imu_status_topic')), self._imu_status, 10)
        self.create_subscription(JointState, str(get('steering_state_topic')),
                                 self._steering, qos_profile_sensor_data)
        self.create_subscription(SpeedState, str(get('speed_topic')), self._speed,
                                 qos_profile_sensor_data)
        self.create_subscription(SupportWheelStatus, str(get('support_state_topic')),
                                 self._support, qos_profile_sensor_data)
        self.create_subscription(SafetyState, str(get('safety_state_topic')),
                                 self._safety, qos_profile_sensor_data)
        self.mode_pub = self.create_publisher(String, str(get('mode_topic')), 10)
        self.heartbeat_pub = self.create_publisher(SafetyHeartbeat, str(get('heartbeat_topic')), 1)
        self.speed_pub = self.create_publisher(SpeedCommand, str(get('speed_command_topic')), 1)
        self.support_pub = self.create_publisher(
            SupportWheelCommand, str(get('support_command_topic')), 1)

        self.create_service(Trigger, 'motorcycle/supervisor/arm', self._arm)
        self.create_service(Trigger, 'motorcycle/supervisor/start_balance', self._start_balance)
        self.create_service(Trigger, 'motorcycle/supervisor/land', self._land)
        self.create_service(SetBool, 'motorcycle/supervisor/emergency_stop', self._estop)
        self.create_service(Trigger, 'motorcycle/supervisor/reset_fault', self._reset_fault)

        self.create_timer(1.0 / float(get('supervisor_frequency_hz')), self._supervise)
        self.create_timer(1.0 / float(get('heartbeat_frequency_hz')), self._heartbeat)
        self.create_timer(1.0 / float(get('drive_command_frequency_hz')), self._drive_command)
        self.create_timer(1.0 / float(get('support_command_frequency_hz')), self._support_command)

    def _store(self, name, message):
        self.latest[name] = message
        self.received[name] = time.monotonic()

    def _imu(self, message): self._store('imu', message)
    def _imu_status(self, message): self._store('imu_status', message)
    def _steering(self, message): self._store('steering', message)
    def _speed(self, message): self._store('speed', message)
    def _support(self, message): self._store('support', message)
    def _safety(self, message): self._store('safety', message)

    def _fresh(self, name, timeout=None):
        return (name in self.received and time.monotonic() - self.received[name]
                <= (self.sensor_timeout if timeout is None else timeout))

    def _all_fresh(self):
        return (all(self._fresh(name) for name in ('imu', 'imu_status', 'steering', 'speed', 'support'))
                and self._fresh('safety', self.safety_timeout))

    def _roll(self):
        imu = self.latest['imu']
        if imu.orientation_covariance[0] == -1.0:
            raise ValueError('IMU orientation unavailable')
        if self.require_orientation_covariance and imu.orientation_covariance[0] <= 0.0:
            raise ValueError('IMU orientation covariance unknown')
        return quaternion_to_roll(imu.orientation)

    def _safe_to_arm(self):
        if not self._all_fresh(): return False
        safety = self.latest['safety']
        support = self.latest['support']
        if self.latest['imu_status'].data not in ('ok', 'gyro_only', 'initialized'):
            return False
        try: roll_ok = abs(self._roll()) <= self.arm_roll
        except ValueError: return False
        return (safety.physical_estop_ok and not safety.emergency_stop_latched
                and safety.watchdog_alive and support.ready
                and support.state == SupportWheelStatus.EXTENDED and roll_ok)

    def _arm(self, request, response):
        del request
        response.success = self.mode == Mode.IDLE and self._safe_to_arm()
        if response.success: self.mode = Mode.SUPPORTED
        response.message = 'SUPPORTED' if response.success else 'Need fresh healthy inputs, level bike, and deployed support wheels'
        return response

    def _start_balance(self, request, response):
        del request
        response.success = self.mode == Mode.SUPPORTED and self._safe_to_arm()
        if response.success: self.mode = Mode.ARMING
        response.message = 'ARMING' if response.success else 'Supervisor is not safely SUPPORTED'
        return response

    def _land(self, request, response):
        del request
        response.success = self.mode == Mode.BALANCING
        if response.success: self.mode = Mode.LANDING
        response.message = 'LANDING' if response.success else 'Landing requires BALANCING mode'
        return response

    def _estop(self, request, response):
        if request.data:
            self.estop_requested = True
            self.mode = Mode.FAULT
            response.success = True
            response.message = 'Emergency stop latched; use reset_fault after physical safety checks'
        else:
            response.success = False
            response.message = 'SetBool false cannot clear a latched emergency stop'
        return response

    def _reset_fault(self, request, response):
        del request
        stopped = self._fresh('speed') and abs(self.latest['speed'].speed_mps) <= self.deploy_speed
        supported = (self._fresh('support') and self.latest['support'].ready
                     and self.latest['support'].state == SupportWheelStatus.EXTENDED)
        physical_ok = self._fresh('safety', self.safety_timeout) and self.latest['safety'].physical_estop_ok
        response.success = self.mode in (Mode.IDLE, Mode.FAULT) and stopped and supported and physical_ok
        if response.success:
            self.estop_requested = False
            self.mode = Mode.IDLE
            self.reset_until = time.monotonic() + 0.5
            response.message = 'MCU reset lease requested; remain IDLE until safety state clears'
        else:
            response.message = 'Reset requires FAULT, low speed, deployed wheels, and released physical E-stop'
        return response

    def _supervise(self):
        if time.monotonic() < self.reset_until:
            self.mode = Mode.IDLE
            self.mode_pub.publish(String(data=self.mode.name))
            return
        if self.mode not in (Mode.IDLE, Mode.FAULT) and not self._all_fresh():
            self.mode = Mode.FAULT
            self.estop_requested = True
        if (self.mode not in (Mode.IDLE, Mode.FAULT) and self._fresh('imu_status')
                and self.latest['imu_status'].data not in ('ok', 'gyro_only', 'initialized')):
            self.mode = Mode.FAULT
            self.estop_requested = True
        if self._fresh('safety', self.safety_timeout):
            safety = self.latest['safety']
            if (not safety.physical_estop_ok or safety.fault_mask != 0
                    or (self.mode not in (Mode.IDLE, Mode.FAULT)
                        and not safety.watchdog_alive)):
                self.mode = Mode.FAULT
                self.estop_requested = True
        if self.mode == Mode.ARMING and self._all_fresh():
            speed = self.latest['speed'].speed_mps
            support = self.latest['support']
            if speed >= self.entry_speed and support.state == SupportWheelStatus.RETRACTED:
                self.mode = Mode.BALANCING
        elif self.mode == Mode.LANDING and self._all_fresh():
            speed = abs(self.latest['speed'].speed_mps)
            support = self.latest['support']
            if speed <= self.deploy_speed and support.state == SupportWheelStatus.EXTENDED:
                self.mode = Mode.SUPPORTED
        self.mode_pub.publish(String(data=self.mode.name))

    def _heartbeat(self):
        self.sequence = (self.sequence + 1) & 0xFFFFFFFF
        message = SafetyHeartbeat()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence = self.sequence
        message.requested_mode = int(self.mode)
        message.emergency_stop = self.estop_requested or self.mode == Mode.FAULT
        message.reset_fault = time.monotonic() < self.reset_until
        message.drive_enable = self.mode in (Mode.ARMING, Mode.BALANCING)
        message.steering_enable = self.mode in (Mode.ARMING, Mode.BALANCING, Mode.LANDING)
        message.support_wheel_motion_enable = self.mode in (Mode.ARMING, Mode.LANDING, Mode.SUPPORTED)
        self.heartbeat_pub.publish(message)

    def _drive_command(self):
        message = SpeedCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence = self.sequence
        message.enabled = self.mode in (Mode.ARMING, Mode.BALANCING)
        message.emergency_stop = self.estop_requested or self.mode == Mode.FAULT
        message.speed_mps = self.target_speed if message.enabled else 0.0
        self.speed_pub.publish(message)

    def _support_command(self):
        message = SupportWheelCommand()
        message.header.stamp = self.get_clock().now().to_msg()
        message.sequence = self.sequence
        if self.mode == Mode.ARMING and self._fresh('speed') and self.latest['speed'].speed_mps >= self.entry_speed:
            message.command = SupportWheelCommand.RETRACT
        elif self.mode in (Mode.LANDING, Mode.SUPPORTED) and self._fresh('speed') and abs(self.latest['speed'].speed_mps) <= self.deploy_speed:
            message.command = SupportWheelCommand.DEPLOY
        else:
            message.command = SupportWheelCommand.NONE
        self.support_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
