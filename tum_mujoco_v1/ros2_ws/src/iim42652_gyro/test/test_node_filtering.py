"""Exercise the actual ROS callback with lightweight transport/message doubles."""
import importlib.util
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock

import pytest
from iim42652_gyro.filtering import GyroLowPass
from iim42652_gyro.integration import OrientationIntegrator


@pytest.fixture
def node_module(monkeypatch):
    names = ['rclpy', 'rclpy.node', 'rclpy.executors', 'rclpy.qos',
             'sensor_msgs', 'sensor_msgs.msg', 'geometry_msgs', 'geometry_msgs.msg',
             'std_srvs', 'std_srvs.srv', 'spidev']
    modules = {name: ModuleType(name) for name in names}
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    modules['rclpy.node'].Node = object
    modules['rclpy.executors'].ExternalShutdownException = type('Shutdown', (Exception,), {})
    modules['rclpy.qos'].qos_profile_sensor_data = object()
    modules['std_srvs.srv'].Trigger = object
    modules['spidev'].SpiDev = object

    def header():
        return SimpleNamespace(stamp=None, frame_id='')

    def vector():
        return SimpleNamespace(x=0., y=0., z=0.)

    class Imu:
        def __init__(self):
            self.header = header()
            self.orientation = SimpleNamespace(w=0.)
            self.orientation_covariance = [0.]*9
            self.linear_acceleration_covariance = [0.]*9
            self.angular_velocity = vector()
            self.linear_acceleration = vector()

    class Vector:
        def __init__(self):
            self.header = header()
            self.vector = vector()

    class Quaternion:
        def __init__(self):
            self.header = header()
            self.quaternion = SimpleNamespace(x=0., y=0., z=0., w=0.)

    modules['sensor_msgs.msg'].Imu = Imu
    modules['geometry_msgs.msg'].Vector3Stamped = Vector
    modules['geometry_msgs.msg'].QuaternionStamped = Quaternion
    path = Path(__file__).parents[1] / 'iim42652_gyro' / 'node.py'
    spec = importlib.util.spec_from_file_location('iim42652_gyro._node_filter_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('integrate_filtered', [False, True])
def test_poll_preserves_raw_and_routes_filtered(node_module, integrate_filtered):
    node = node_module.GyroNode.__new__(node_module.GyroNode)
    node.sensor = SimpleNamespace(sample_imu=lambda: ((0., 0., 9.80665), (1.1, 2.2, 3.3)))
    node.bias = [0.1, 0.2, 0.3]
    node.frame = 'imu_link'
    node.reference_frame = 'imu_initial'
    node.covariance = [0.]*9
    node.gyro_filter = GyroLowPass()
    node.gyro_filter.update((0, 0, 0), 0)
    node.integrator = Mock()
    node.integrator.update.return_value = ((0, 0, 0, 1), False)
    node.integration_use_filtered = integrate_filtered
    for name in ('publisher', 'orientation_publisher', 'angles_publisher',
                 'velocity_publisher', 'filtered_velocity_publisher'):
        setattr(node, name, Mock())
    stamp = object()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp))
    with __import__('unittest.mock', fromlist=['patch']).patch.object(node_module.time, 'monotonic', return_value=0.01):
        node.poll()
    raw = node.publisher.publish.call_args.args[0]
    filtered = node.filtered_velocity_publisher.publish.call_args.args[0]
    unfiltered = node.velocity_publisher.publish.call_args.args[0]
    assert raw.linear_acceleration.z == pytest.approx(9.80665)
    assert (raw.angular_velocity.x, raw.angular_velocity.y, raw.angular_velocity.z) == pytest.approx((1, 2, 3))
    assert (unfiltered.vector.x, unfiltered.vector.y, unfiltered.vector.z) == pytest.approx((1, 2, 3))
    assert 0 < filtered.vector.x < 1
    for publisher in (node.publisher, node.orientation_publisher, node.angles_publisher,
                      node.velocity_publisher, node.filtered_velocity_publisher):
        assert publisher.publish.call_args.args[0].header.stamp is stamp
    expected = ((filtered.vector.x, filtered.vector.y, filtered.vector.z)
                if integrate_filtered else (1, 2, 3))
    assert node.integrator.update.call_args.args[0] == pytest.approx(expected)


def test_reset_clears_filter_history(node_module):
    node = node_module.GyroNode.__new__(node_module.GyroNode)
    node.integrator = OrientationIntegrator()
    node.gyro_filter = GyroLowPass()
    node.gyro_filter.update((1, 2, 3), 0)
    response = node.reset_orientation(None, SimpleNamespace())
    assert response.success
    assert node.gyro_filter.value is None
    assert node.integrator.previous is None
