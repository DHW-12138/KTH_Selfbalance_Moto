"""Experimental bench-only ROS 2 attitude estimator."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import Imu
from geometry_msgs.msg import QuaternionStamped, Vector3Stamped
from std_msgs.msg import String
from .attitude import AttitudeEstimator
from .integration import quaternion_to_rpy


class AttitudeNode(Node):
    def __init__(self):
        super().__init__('imu_attitude_estimator')
        defaults = [('correction_gain', 1.0), ('max_dt', 0.1), ('gravity_tolerance', 0.15),
                    ('raw_topic', 'motorcycle/imu/data_raw'),
                    ('data_topic', 'motorcycle/imu/data'),
                    ('orientation_topic', 'motorcycle/imu/attitude'),
                    ('rpy_topic', 'motorcycle/imu/rpy'),
                    ('status_topic', 'motorcycle/imu/attitude_status'),
                    ('orientation_variance', 0.0)]
        for name, value in defaults:
            self.declare_parameter(name, value)
        self.estimator = AttitudeEstimator(*(float(self.get_parameter(k).value) for k in
                                              ('correction_gain', 'max_dt', 'gravity_tolerance')))
        get = lambda name: self.get_parameter(name).value
        variance = float(get('orientation_variance'))
        if not math.isfinite(variance) or variance < 0:
            raise ValueError('orientation_variance must be finite and nonnegative')
        self.orientation_covariance = [variance if i in (0, 4, 8) else 0.0 for i in range(9)]
        self.data_pub = self.create_publisher(Imu, str(get('data_topic')), qos_profile_sensor_data)
        self.orientation_pub = self.create_publisher(
            QuaternionStamped, str(get('orientation_topic')), qos_profile_sensor_data)
        self.rpy_pub = self.create_publisher(Vector3Stamped, str(get('rpy_topic')), qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, str(get('status_topic')), 10)
        self.create_subscription(Imu, str(get('raw_topic')), self.receive, qos_profile_sensor_data)
        self.get_logger().warning('Bench evaluation only: no vehicle acceleration compensation; yaw drifts.')

    def receive(self, msg):
        if msg.angular_velocity_covariance[0] == -1 or msg.linear_acceleration_covariance[0] == -1:
            self.status_pub.publish(String(data='sensor_data_unavailable'))
            return
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        accel = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            q, status = self.estimator.update(gyro, accel, stamp)
        except ValueError:
            q, status = None, 'invalid_sample'
        self.status_pub.publish(String(data=status))
        if q is None:
            return
        out = QuaternionStamped()
        out.header = msg.header
        out.quaternion.x, out.quaternion.y, out.quaternion.z, out.quaternion.w = q
        self.orientation_pub.publish(out)
        fused = Imu()
        fused.header = msg.header
        fused.orientation = out.quaternion
        fused.orientation_covariance = self.orientation_covariance
        fused.angular_velocity = msg.angular_velocity
        fused.angular_velocity_covariance = msg.angular_velocity_covariance
        fused.linear_acceleration = msg.linear_acceleration
        fused.linear_acceleration_covariance = msg.linear_acceleration_covariance
        self.data_pub.publish(fused)
        rpy = Vector3Stamped()
        rpy.header = msg.header
        rpy.vector.x, rpy.vector.y, rpy.vector.z = quaternion_to_rpy(q)
        self.rpy_pub.publish(rpy)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = AttitudeNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
