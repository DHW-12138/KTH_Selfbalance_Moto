"""ROS 2 wrapper for the gravity-aided quaternion error-state EKF."""
import rclpy
from geometry_msgs.msg import QuaternionStamped, Vector3Stamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .ekf import AttitudeErrorStateEkf
from .integration import quaternion_to_rpy


class EkfAttitudeNode(Node):
    def __init__(self):
        super().__init__('imu_ekf')
        defaults = dict(
            raw_topic='motorcycle/imu/data_raw',
            data_topic='motorcycle/imu/data',
            orientation_topic='motorcycle/imu/attitude',
            rpy_topic='motorcycle/imu/rpy',
            status_topic='motorcycle/imu/attitude_status',
            bias_topic='motorcycle/imu/gyro_bias_estimate',
            reset_service='motorcycle/imu/ekf/reset',
            max_dt=0.1,
            gravity_tolerance=0.15,
            gyro_noise_std_rad_s_sqrt_hz=0.01,
            gyro_bias_random_walk_std_rad_s2_sqrt_hz=0.0005,
            accel_direction_std=0.05,
            initial_tilt_std_rad=0.0872665,
            initial_yaw_std_rad=3.14159,
            initial_bias_std_rad_s=0.02,
            max_abs_bias_rad_s=0.2,
            validated_for_control=False,
        )
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        get = lambda name: self.get_parameter(name).value
        self.validated_for_control = bool(get('validated_for_control'))
        self.ekf = AttitudeErrorStateEkf(
            max_dt=float(get('max_dt')),
            gravity_tolerance=float(get('gravity_tolerance')),
            gyro_noise_std=float(get('gyro_noise_std_rad_s_sqrt_hz')),
            bias_random_walk_std=float(
                get('gyro_bias_random_walk_std_rad_s2_sqrt_hz')),
            accel_direction_std=float(get('accel_direction_std')),
            initial_tilt_std=float(get('initial_tilt_std_rad')),
            initial_yaw_std=float(get('initial_yaw_std_rad')),
            initial_bias_std=float(get('initial_bias_std_rad_s')),
            max_abs_bias=float(get('max_abs_bias_rad_s')),
        )
        self.data_pub = self.create_publisher(
            Imu, str(get('data_topic')), qos_profile_sensor_data)
        self.orientation_pub = self.create_publisher(
            QuaternionStamped, str(get('orientation_topic')), qos_profile_sensor_data)
        self.rpy_pub = self.create_publisher(
            Vector3Stamped, str(get('rpy_topic')), qos_profile_sensor_data)
        self.bias_pub = self.create_publisher(
            Vector3Stamped, str(get('bias_topic')), qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, str(get('status_topic')), 10)
        self.create_subscription(
            Imu, str(get('raw_topic')), self.receive, qos_profile_sensor_data)
        self.create_service(Trigger, str(get('reset_service')), self.reset)
        self.get_logger().warning(
            'Gravity-aided EKF has no yaw reference; dynamic vehicle validation is required. '
            f'validated_for_control={self.validated_for_control}')

    def reset(self, request, response):
        del request
        self.ekf.reset()
        response.success = True
        response.message = 'EKF reset; keep the motorcycle stationary for gravity initialization'
        return response

    def _publish_status(self, status):
        value = status if self.validated_for_control else f'ekf_unvalidated_{status}'
        self.status_pub.publish(String(data=value))

    def receive(self, message):
        if (message.angular_velocity_covariance[0] == -1.0
                or message.linear_acceleration_covariance[0] == -1.0):
            self._publish_status('sensor_data_unavailable')
            return
        gyro = (message.angular_velocity.x, message.angular_velocity.y,
                message.angular_velocity.z)
        acceleration = (message.linear_acceleration.x,
                        message.linear_acceleration.y,
                        message.linear_acceleration.z)
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        try:
            quaternion, status = self.ekf.update(gyro, acceleration, stamp)
        except ValueError as exc:
            self.get_logger().error(f'EKF sample rejected: {exc}', throttle_duration_sec=1.0)
            self._publish_status('invalid_sample')
            return
        self._publish_status(status)
        if quaternion is None:
            return
        orientation = QuaternionStamped()
        orientation.header = message.header
        (orientation.quaternion.x, orientation.quaternion.y,
         orientation.quaternion.z, orientation.quaternion.w) = quaternion.tolist()
        self.orientation_pub.publish(orientation)

        fused = Imu()
        fused.header = message.header
        fused.orientation = orientation.quaternion
        if self.validated_for_control:
            fused.orientation_covariance = self.ekf.orientation_covariance.reshape(-1).tolist()
        else:
            # Zero means unknown in sensor_msgs/Imu. The controller rejects it.
            fused.orientation_covariance = [0.0] * 9
        corrected_gyro = [float(value - bias)
                          for value, bias in zip(gyro, self.ekf.bias)]
        (fused.angular_velocity.x, fused.angular_velocity.y,
         fused.angular_velocity.z) = corrected_gyro
        fused.angular_velocity_covariance = message.angular_velocity_covariance
        fused.linear_acceleration = message.linear_acceleration
        fused.linear_acceleration_covariance = message.linear_acceleration_covariance
        self.data_pub.publish(fused)

        rpy = Vector3Stamped()
        rpy.header = message.header
        rpy.vector.x, rpy.vector.y, rpy.vector.z = quaternion_to_rpy(quaternion)
        self.rpy_pub.publish(rpy)
        bias = Vector3Stamped()
        bias.header = message.header
        bias.vector.x, bias.vector.y, bias.vector.z = self.ekf.bias.tolist()
        self.bias_pub.publish(bias)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = EkfAttitudeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
