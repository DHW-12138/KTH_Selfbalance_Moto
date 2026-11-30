"""Single-owner CAN bridge with supervised speed command heartbeat."""
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from motorcycle_interfaces.msg import (
    SafetyHeartbeat, SafetyState, SpeedCommand, SpeedState, SteeringCommand,
    SupportWheelCommand, SupportWheelPosition, SupportWheelStatus,
)

from .can_transport import Transport, RATES, decode_brake_status
from .cubemars_protocol import (
    STEERING_DEFAULT_ACCELERATION_ERPM_S2, STEERING_DEFAULT_SPEED_ERPM,
    STEERING_ZERO_RAD, decode_state, position_velocity_command,
)
from .safety_protocol import STATE_ID, decode_state as decode_safety_state
from .speed_protocol import decode_speed_frame, SpeedState as DecodedSpeed, SpeedError
from .supportwheel_protocol import (
    decode_support_wheel_frame, SupportWheelPosition as DecodedPosition,
    SupportWheelStatus as DecodedStatus, SupportWheelError,
)


class CanBridge(Node):
    def __init__(self):
        super().__init__('can_bridge')
        defaults = dict(port='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0',
                        serial_baud=2000000, can_bitrate=500000,
                        support_poll_hz=5.0, feedback_timeout_s=1.5,
                        command_timeout_s=0.5, max_speed_kmh=70.0,
                        steering_device_id=-1, steering_allow_position_commands=False,
                        steering_min_rad=0.0, steering_max_rad=0.0,
                        steering_feedback_timeout_s=0.2,
                        steering_joint_to_motor_ratio=1.0,
                        steering_joint_offset_rad=STEERING_ZERO_RAD,
                        steering_joint_sign=1.0,
                        steering_speed_erpm=STEERING_DEFAULT_SPEED_ERPM,
                        steering_acceleration_erpm_s2=STEERING_DEFAULT_ACCELERATION_ERPM_S2,
                        safety_heartbeat_timeout_s=0.15,
                        receive_frequency_hz=100.0,
                        command_frequency_hz=10.0,
                        speed_poll_frequency_hz=5.0,
                        safety_tx_frequency_hz=50.0,
                        diagnostics_frequency_hz=2.0,
                        brake_manual_service_enabled=False)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        p = lambda name: self.get_parameter(name).value
        hz, self.timeout = p('support_poll_hz'), p('feedback_timeout_s')
        if not math.isfinite(hz) or not 0 <= hz <= 20:
            raise ValueError('support_poll_hz must be 0..20 (0 disables queries)')
        if not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('feedback_timeout_s must be finite and positive')
        if p('can_bitrate') not in RATES:
            raise ValueError('Unsupported CAN bitrate')
        self.command_timeout = p('command_timeout_s')
        self.maximum = p('max_speed_kmh')
        if not math.isfinite(self.command_timeout) or not 0.2 <= self.command_timeout <= 5:
            raise ValueError('command_timeout_s must be 0.2..5')
        if not math.isfinite(self.maximum) or not 0 < self.maximum <= 6553.5:
            raise ValueError('invalid max_speed_kmh')
        self.steering_id = p('steering_device_id')
        self.steering_allow = p('steering_allow_position_commands')
        self.steering_min = p('steering_min_rad')
        self.steering_max = p('steering_max_rad')
        self.steering_timeout = p('steering_feedback_timeout_s')
        self.steering_ratio = p('steering_joint_to_motor_ratio')
        self.steering_offset = p('steering_joint_offset_rad')
        self.steering_sign = p('steering_joint_sign')
        self.steering_speed_erpm = p('steering_speed_erpm')
        self.steering_acceleration_erpm_s2 = p('steering_acceleration_erpm_s2')
        self.safety_timeout = p('safety_heartbeat_timeout_s')
        self.brake_manual_enabled = bool(p('brake_manual_service_enabled'))
        if not isinstance(self.steering_id, int) or not -1 <= self.steering_id <= 255:
            raise ValueError('steering_device_id must be -1 or 0..255')
        if not all(math.isfinite(v) for v in (self.steering_min, self.steering_max, self.steering_timeout)) or self.steering_timeout <= 0:
            raise ValueError('Invalid steering limits or timeout')
        if self.steering_allow and (self.steering_id < 0 or self.steering_min >= self.steering_max):
            raise ValueError('Steering motion requires a device ID and explicit min/max limits')
        if (not math.isfinite(self.steering_ratio) or self.steering_ratio <= 0
                or self.steering_sign not in (-1.0, 1.0)
                or not math.isfinite(self.steering_offset)):
            raise ValueError('Invalid steering joint/motor mapping')
        if (not math.isfinite(self.steering_speed_erpm)
                or not -327680 <= self.steering_speed_erpm <= 327670
                or not math.isfinite(self.steering_acceleration_erpm_s2)
                or not 0 <= self.steering_acceleration_erpm_s2 <= 327670):
            raise ValueError('Invalid steering position-velocity speed or acceleration')
        if not math.isfinite(self.safety_timeout) or not 0.05 <= self.safety_timeout <= 1.0:
            raise ValueError('safety_heartbeat_timeout_s must be 0.05..1.0')
        frequencies = {name: float(p(name)) for name in (
            'receive_frequency_hz', 'command_frequency_hz', 'speed_poll_frequency_hz',
            'safety_tx_frequency_hz', 'diagnostics_frequency_hz')}
        if not all(math.isfinite(value) and value > 0 for value in frequencies.values()):
            raise ValueError('CAN bridge frequencies must be finite and positive')
        self.steering_last = None
        self.steering_fault = None
        self.last_command = None
        self.last_speed_command_sequence = None
        self.last_steering_command_sequence = None
        self.last_support_command_sequence = None
        self.last_safety_heartbeat = None
        self.last_safety_sequence = 0
        self.safety_request = None
        self.safety_state_last = None
        self.safety_state_decoded = None
        self.safety_sent = {}
        self.enabled = False
        self.target = 0
        self.must_disarm = True
        self.last = dict(speed=None, position=None, status=None)
        self.errors = {}
        self.io_error = None
        self.poll_after = time.monotonic() + 0.2
        self.speed_pub = self.create_publisher(SpeedState, 'motorcycle/speed/state', qos_profile_sensor_data)
        self.position_pub = self.create_publisher(SupportWheelPosition, 'motorcycle/support_wheel/position', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(SupportWheelStatus, 'motorcycle/support_wheel/status', qos_profile_sensor_data)
        self.diag_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self.steering_pub = self.create_publisher(JointState, 'motorcycle/steering/state', qos_profile_sensor_data)
        self.create_subscription(SteeringCommand, 'motorcycle/steering/command', self.steering_command, 1)
        self.safety_pub = self.create_publisher(SafetyState, 'motorcycle/safety/state', qos_profile_sensor_data)
        self.create_subscription(SafetyHeartbeat, 'motorcycle/safety/heartbeat', self.safety_heartbeat, 1)
        self.create_subscription(SupportWheelCommand, 'motorcycle/support_wheel/command', self.support_command, 1)
        self.brake_status_pub = self.create_publisher(Bool, 'motorcycle/brake/commanded_state', 10)
        self.create_service(SetBool, 'motorcycle/brake/set', self.brake_request)
        self.transport = Transport(p('port'), p('serial_baud'), p('can_bitrate'))
        self.transport.speed(0)
        self.create_subscription(SpeedCommand, 'motorcycle/speed/command', self.command, 1)
        clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / frequencies['receive_frequency_hz'], self.receive, clock=clock)
        if hz > 0:
            self.create_timer(1.0 / hz, self.poll, clock=clock)
        self.create_timer(1.0 / frequencies['command_frequency_hz'], self.transmit, clock=clock)
        self.create_timer(1.0 / frequencies['speed_poll_frequency_hz'], self.speed_poll, clock=clock)
        self.create_timer(1.0 / frequencies['safety_tx_frequency_hz'], self.transmit_safety, clock=clock)
        self.create_timer(1.0 / frequencies['diagnostics_frequency_hz'], self.diagnostics, clock=clock)
        self.get_logger().info('CAN bridge ready in STOP; configuration sent, not verified.')

    def healthy(self):
        last = self.last['speed']
        return (self.io_error is None and 'speed' not in self.errors
                and last is not None and time.monotonic() - last < self.timeout)

    @staticmethod
    def sequence_is_newer(sequence, previous):
        if previous is None:
            return True
        difference = (int(sequence) - int(previous)) & 0xFFFFFFFF
        return difference != 0 and difference < 0x80000000

    def safety_fresh(self):
        return (self.io_error is None and self.last_safety_heartbeat is not None
                and time.monotonic() - self.last_safety_heartbeat <= self.safety_timeout
                and self.safety_request is not None
                and not self.safety_request.emergency_stop)

    def mcu_safety_fresh(self):
        state = self.safety_state_decoded
        return (state is not None and self.safety_state_last is not None
                and time.monotonic() - self.safety_state_last <= self.safety_timeout * 2.0
                and state.watchdog_alive and state.physical_estop_ok
                and not state.emergency_stop_latched and state.interlocks_healthy)

    def safety_heartbeat(self, msg):
        if not self.sequence_is_newer(msg.sequence, self.last_safety_sequence):
            self.get_logger().warning('Rejected stale safety-heartbeat sequence')
            return
        self.last_safety_sequence = int(msg.sequence)
        self.last_safety_heartbeat = time.monotonic()
        self.safety_request = msg
        if msg.emergency_stop:
            self.enabled = False
            self.must_disarm = True
            self.target = 0
        self.transmit_safety()

    def transmit_safety(self):
        if self.io_error is not None:
            return
        request = self.safety_request
        fresh = self.safety_fresh()
        sequence = self.last_safety_sequence
        mode = request.requested_mode if request is not None else SafetyHeartbeat.MODE_FAULT
        emergency = not fresh or (request.emergency_stop if request is not None else True)
        try:
            self.transport.safety_heartbeat(
                sequence, mode, emergency,
                fresh and request.reset_fault,
                fresh and request.drive_enable,
                fresh and request.steering_enable,
                fresh and request.support_wheel_motion_enable)
            self.safety_sent[sequence & 0xFFFF] = time.monotonic()
            if len(self.safety_sent) > 256:
                self.safety_sent.pop(next(iter(self.safety_sent)))
        except (OSError, ValueError) as exc:
            if isinstance(exc, OSError):
                self.io_failed(exc)
            else:
                self.get_logger().error(f'Invalid safety heartbeat: {exc}')

    def command(self, msg):
        if self.io_error is not None:
            return
        now = time.monotonic()
        expired = self.last_command is None or now - self.last_command > self.command_timeout
        if not self.sequence_is_newer(msg.sequence, self.last_speed_command_sequence):
            return
        self.last_speed_command_sequence = int(msg.sequence)
        self.last_command = now
        if msg.emergency_stop or not msg.enabled:
            self.enabled = False
            self.target = 0
            self.must_disarm = bool(msg.emergency_stop)
        elif (expired or self.must_disarm or not self.healthy() or not self.safety_fresh()
              or not self.safety_request.drive_enable
              or not math.isfinite(msg.speed_mps)
              or not 0 < msg.speed_mps * 3.6 <= self.maximum):
            self.enabled = False
            self.must_disarm = True
        elif not self.mcu_safety_fresh() or not self.safety_state_decoded.drive_enabled:
            # The MCU-applied gate may trail a new ARMING lease by one state frame.
            # Stop locally without latching a re-arm cycle; the supervisor and MCU
            # still own the independent fault latches.
            self.enabled = False
            self.target = 0
        else:
            self.enabled = True
            self.target = int(math.floor(msg.speed_mps * 36 + 0.5))
        self.transmit()

    def transmit(self):
        if self.io_error is not None:
            return
        if (not self.healthy() or not self.safety_fresh()
                or not self.safety_request.drive_enable or self.last_command is None
                or time.monotonic() - self.last_command > self.command_timeout):
            self.enabled = False
            self.must_disarm = True
        elif not self.mcu_safety_fresh() or not self.safety_state_decoded.drive_enabled:
            self.enabled = False
        try:
            self.transport.speed(1, self.target) if self.enabled else self.transport.speed(0)
        except OSError as exc:
            self.io_failed(exc)

    def steering_command(self, msg):
        if not self.sequence_is_newer(msg.sequence, self.last_steering_command_sequence):
            return
        self.last_steering_command_sequence = int(msg.sequence)
        if (msg.emergency_stop or not msg.enabled or not self.safety_fresh()
                or not self.safety_request.steering_enable
                or not self.mcu_safety_fresh() or not self.safety_state_decoded.steering_enabled
                or not self.steering_allow or self.steering_id < 0 or self.io_error is not None
                or self.steering_fault != 0 or self.steering_last is None
                or time.monotonic() - self.steering_last > self.steering_timeout):
            self.get_logger().warning('Steering command rejected: disabled or no fresh fault-free feedback')
            return
        if (not math.isfinite(msg.position_rad)
                or not self.steering_min <= msg.position_rad <= self.steering_max):
            self.get_logger().warning('Steering command rejected: invalid or outside limits')
            return
        try:
            motor_position = (self.steering_offset
                              + self.steering_sign * self.steering_ratio * msg.position_rad)
            identifier, data = position_velocity_command(
                self.steering_id, motor_position,
                self.steering_speed_erpm, self.steering_acceleration_erpm_s2)
            self.transport.extended_data(identifier, data)
        except (ValueError, OSError) as exc:
            if isinstance(exc, OSError):
                self.io_failed(exc)
            else:
                self.get_logger().error(f'Steering command rejected: {exc}')

    def support_command(self, msg):
        if not self.sequence_is_newer(msg.sequence, self.last_support_command_sequence):
            return
        self.last_support_command_sequence = int(msg.sequence)
        if (not self.safety_fresh() or not self.safety_request.support_wheel_motion_enable
                or not self.mcu_safety_fresh()
                or not self.safety_state_decoded.support_motion_enabled
                or msg.command not in (SupportWheelCommand.NONE,
                                       SupportWheelCommand.DEPLOY,
                                       SupportWheelCommand.RETRACT)):
            self.get_logger().warning('Support-wheel command rejected by safety lease')
            return
        code = {SupportWheelCommand.NONE: 0, SupportWheelCommand.DEPLOY: 2,
                SupportWheelCommand.RETRACT: 3}[msg.command]
        try:
            self.transport.support_motion(code)
        except OSError as exc:
            self.io_failed(exc)

    def steering_feedback(self, identifier, data):
        if self.steering_id < 0:
            return
        try:
            state = decode_state(identifier, data, self.steering_id)
        except ValueError as exc:
            self.steering_fault = None
            self.get_logger().warning(f'Invalid steering feedback: {exc}')
            return
        if state is None:
            return
        self.steering_last = time.monotonic()
        self.steering_fault = state.fault
        joint_position = ((state.position_rad - self.steering_offset)
                          / (self.steering_sign * self.steering_ratio))
        joint_velocity = state.velocity_rad_s / (self.steering_sign * self.steering_ratio)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['steering_joint']
        msg.position = [joint_position]
        msg.velocity = [joint_velocity]
        # Iq is electrical current, not a verified joint torque: effort omitted.
        self.steering_pub.publish(msg)

    def brake_request(self, request, response):
        if not self.brake_manual_enabled:
            response.success = False
            response.message = 'Manual brake service is disabled; MCU safety policy owns the brake'
            return response
        if self.io_error is not None:
            response.success = False
            response.message = 'CAN transport unavailable'
            return response
        if (not request.data and (not self.mcu_safety_fresh()
                                  or self.safety_state_decoded.brake_applied)):
            response.success = False
            response.message = 'Brake release rejected by MCU safety state'
            return response
        try:
            self.transport.brake(request.data)
        except OSError as exc:
            self.io_failed(exc)
            response.success = False
            response.message = 'Serial write failed; brake state unknown'
            return response
        response.success = True
        response.message = 'Written to adapter; delivery and brake actuation not confirmed'
        return response

    def speed_poll(self):
        if self.io_error is None and time.monotonic() >= self.poll_after:
            try:
                self.transport.speed(2)
            except OSError as exc:
                self.io_failed(exc)

    def io_failed(self, exc):
        # Stop using this session after any IO failure; avoid repeated writes/logging.
        self.io_error = str(exc)
        self.transport.close()
        self.get_logger().error(f'USB-CAN session failed: {exc}; restart node after fixing connection')

    def poll(self):
        if self.io_error is not None or time.monotonic() < self.poll_after:
            return
        try:
            self.transport.query(4)
            self.transport.query(5)
        except OSError as exc:
            self.io_failed(exc)

    def receive(self):
        if self.io_error is not None:
            return
        try:
            frames = self.transport.receive()
        except OSError as exc:
            self.io_failed(exc)
            return
        for frame in frames:
            if len(frame) == 3:
                self.steering_feedback(frame[0], frame[1])
                continue
            identifier, data = frame
            if identifier == STATE_ID:
                try:
                    decoded_safety = decode_safety_state(identifier, data)
                except ValueError as exc:
                    self.errors['safety'] = str(exc)
                    continue
                self.safety_state_last = time.monotonic()
                self.safety_state_decoded = decoded_safety
                sent = self.safety_sent.get(decoded_safety.sequence)
                msg = SafetyState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.last_heartbeat_sequence = decoded_safety.sequence
                msg.watchdog_alive = decoded_safety.watchdog_alive
                msg.emergency_stop_latched = decoded_safety.emergency_stop_latched
                msg.physical_estop_ok = decoded_safety.physical_estop_ok
                msg.interlocks_healthy = decoded_safety.interlocks_healthy
                msg.drive_enabled = decoded_safety.drive_enabled
                msg.steering_enabled = decoded_safety.steering_enabled
                msg.support_motion_enabled = decoded_safety.support_motion_enabled
                msg.brake_applied = decoded_safety.brake_applied
                msg.fault_mask = decoded_safety.fault_mask
                msg.heartbeat_round_trip_s = -1.0 if sent is None else time.monotonic() - sent
                self.safety_pub.publish(msg)
                continue
            if identifier == 0x301:
                try:
                    commanded = decode_brake_status(identifier, data)
                except ValueError:
                    self.get_logger().warning('Invalid brake commanded-state frame')
                    continue
                self.brake_status_pub.publish(Bool(data=commanded))
                continue
            if identifier not in (0x201, 0x101):
                continue
            source = 'speed' if identifier == 0x201 else 'support'
            try:
                decoded = (decode_speed_frame(identifier, data) if source == 'speed'
                           else decode_support_wheel_frame(identifier, data))
            except ValueError as exc:
                self.errors[source] = f'Invalid frame: {exc}'
                continue
            if isinstance(decoded, (SpeedError, SupportWheelError)):
                self.errors[source] = f'Controller error {decoded.code}'
                continue
            # Controller errors are latched until node restart: ordinary feedback
            # does not acknowledge that a controller fault has been cleared.
            stamp = self.get_clock().now().to_msg()
            if isinstance(decoded, DecodedSpeed):
                msg = SpeedState()
                for name in ('speed_mps', 'wheel_rad_s', 'motor_rad_s', 'throttle_ratio'):
                    setattr(msg, name, getattr(decoded, name))
                publisher, key = self.speed_pub, 'speed'
            elif isinstance(decoded, DecodedPosition):
                msg = SupportWheelPosition(position_adc=decoded.position_adc)
                publisher, key = self.position_pub, 'position'
            elif isinstance(decoded, DecodedStatus):
                msg = SupportWheelStatus(state=int(decoded), fault_code=0, ready=True)
                publisher, key = self.status_pub, 'status'
            else:
                continue
            msg.header.stamp = stamp
            publisher.publish(msg)
            self.last[key] = time.monotonic()

    def diagnostics(self):
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        now = time.monotonic()
        for key, last in self.last.items():
            source = 'speed' if key == 'speed' else 'support'
            d = DiagnosticStatus(name=f'can_bridge/{key}', hardware_id='Waveshare USB-CAN-A')
            error = self.io_error or self.errors.get(source)
            if error:
                d.level, d.message = DiagnosticStatus.ERROR, error
            elif last is None or now - last > self.timeout:
                d.level, d.message = DiagnosticStatus.STALE, 'No fresh valid feedback'
            else:
                d.level, d.message = DiagnosticStatus.OK, 'Fresh feedback'
            array.status.append(d)
        if self.steering_id >= 0:
            d = DiagnosticStatus(name='can_bridge/steering', hardware_id='CubeMars')
            if self.io_error or (self.steering_fault is not None and self.steering_fault != 0):
                d.level, d.message = DiagnosticStatus.ERROR, f'CAN error or motor fault: {self.steering_fault}'
            elif self.steering_last is None or now - self.steering_last > self.steering_timeout:
                d.level, d.message = DiagnosticStatus.STALE, 'No fresh motor feedback'
            else:
                d.level, d.message = DiagnosticStatus.OK, 'Fresh motor feedback; output axis mapping unverified'
            array.status.append(d)
        d = DiagnosticStatus(name='can_bridge/safety_mcu', hardware_id='motorcycle-safety-mcu')
        safety_error = self.errors.get('safety')
        if self.io_error or safety_error:
            d.level, d.message = DiagnosticStatus.ERROR, self.io_error or safety_error
        elif self.safety_state_last is None or now - self.safety_state_last > self.safety_timeout * 2:
            d.level, d.message = DiagnosticStatus.STALE, 'No fresh MCU safety state'
        elif not self.safety_fresh():
            d.level, d.message = DiagnosticStatus.ERROR, 'Host safety lease expired or E-stop requested'
        else:
            d.level, d.message = DiagnosticStatus.OK, 'MCU safety state and host lease are fresh'
        array.status.append(d)
        self.diag_pub.publish(array)

    def destroy_node(self):
        try:
            if self.io_error is None:
                self.transport.speed(0)
                self.transport.safety_heartbeat(
                    self.last_safety_sequence, SafetyHeartbeat.MODE_FAULT,
                    True, False, False, False, False)
        except OSError:
            pass
        finally:
            self.transport.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CanBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
