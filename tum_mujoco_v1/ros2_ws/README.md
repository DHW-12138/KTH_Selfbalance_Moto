# Self-Balancing Motorcycle ROS 2 Integration

This ROS 2 Jazzy workspace integrates the IIM42652 IMU, the host/MCU CAN
bridge, the safety supervisor, and the gain-scheduled LQI balance controller.
The canonical interface contract is documented in
[`docs/INTEGRATION_INTERFACES.md`](docs/INTEGRATION_INTERFACES.md).

## Safety status

The repository is safe by default:

- steering CAN motion is disabled (`steering_device_id: -1` and
  `steering_allow_position_commands: false`);
- the mounted IMU bias, axes, covariance, and steering linkage mapping are
  intentionally left unvalidated;
- the supervisor will not arm while fused orientation covariance is unknown;
- a fresh 50 Hz safety lease is required for all actuator enables;
- stale inputs, a physical E-stop, an MCU fault, or a missed watchdog lease
  disables propulsion and steering.

Do not enable a real actuator until the calibration and fault-injection gates
in `docs/INTEGRATION_INTERFACES.md` have been completed.

## Packages

| Package | Responsibility |
| --- | --- |
| `iim42652_gyro` | Read the SPI IMU and publish raw data plus EKF attitude/bias estimates |
| `motorcycle_interfaces` | Canonical ROS messages shared by all layers |
| `motorcycle_can_bridge` | Convert ROS commands/states to the existing CAN protocols |
| `bike_control` | Run the gain-scheduled LQI from fused IMU, steering, and speed feedback |
| `bike_supervisor` | Own the operating state machine and issue the host safety lease |
| `bike_bringup` | Hardware and no-motion integration launch files |
| `bike_drivers` | No-motion integration test hardware mock |

The target-independent MCU watchdog/interlock reference implementation is in
`../../firmware/safety_watchdog`.

## Build

On the Raspberry Pi with ROS 2 Jazzy:

```bash
cd ~/tum_mujoco_v1/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The code is also build-tested with ROS 2 Humble on the development computer.
Jazzy on the Raspberry Pi remains the deployment target.

## No-hardware integration test

This launch uses a no-motion mock for IMU, CAN feedback, and MCU safety state,
while running the real supervisor and real LQI node:

```bash
ros2 launch bike_bringup mock_bringup.launch.py
```

In another sourced terminal:

```bash
ros2 service call /motorcycle/supervisor/arm std_srvs/srv/Trigger '{}'
ros2 service call /motorcycle/supervisor/start_balance std_srvs/srv/Trigger '{}'
ros2 topic echo /motorcycle/supervisor/mode
ros2 topic hz /motorcycle/imu/data
ros2 topic hz /motorcycle/steering/command
ros2 topic hz /motorcycle/safety/heartbeat
```

The expected path is `IDLE -> SUPPORTED -> ARMING -> BALANCING`. To stop:

```bash
ros2 service call /motorcycle/supervisor/land std_srvs/srv/Trigger '{}'
```

The mock should return through `LANDING -> SUPPORTED`.

## Hardware launch

After all parameters have been calibrated and reviewed:

```bash
ros2 launch bike_bringup bringup.launch.py
```

This starts:

1. the IIM42652 SPI reader;
2. the quaternion error-state EKF publishing `/motorcycle/imu/data`;
3. the CAN bridge publishing actuator and MCU safety feedback;
4. the LQI controller;
5. the safety supervisor.

All frequencies, timeouts, topic names used by configurable nodes, axis signs,
and actuator limits are in `src/bike_bringup/config/params.yaml`.

The hardware launch defaults to the EKF. The earlier gravity-corrected
complementary estimator remains available for comparison:

```bash
ros2 launch bike_bringup bringup.launch.py attitude_estimator:=complementary
```

## Supervisor services

```text
/motorcycle/supervisor/arm             std_srvs/srv/Trigger
/motorcycle/supervisor/start_balance   std_srvs/srv/Trigger
/motorcycle/supervisor/land            std_srvs/srv/Trigger
/motorcycle/supervisor/emergency_stop  std_srvs/srv/SetBool
/motorcycle/supervisor/reset_fault     std_srvs/srv/Trigger
```

`emergency_stop` only accepts `data: true`. A false request cannot clear the
latched stop. `reset_fault` is accepted only at low speed, with the support
wheels deployed and the physical E-stop released; the MCU independently
decides whether its own latch can be cleared.

## Tests

```bash
# ROS-independent LQI tests
python3 -m pytest src/bike_control/test -q

# CAN protocol tests (requires pyserial)
python3 -m pytest src/Moto_CAN_Bridge/test -q

# IMU and EKF unit tests
python3 -m pytest src/iim42652_gyro/test -q

# MCU safety state-machine host test
cd ../../firmware/safety_watchdog
cc -std=c11 -Wall -Wextra -Werror safety_watchdog.c test_safety_watchdog.c \
  -o /tmp/hk_safety_watchdog_test
/tmp/hk_safety_watchdog_test
```

## Provenance and limitations

`bike_control/config/lqi_simulation_source.json` is copied from the simulation
LQI tuning output. Its straight-line path-hold block is deliberately disabled
at runtime because the real vehicle has no lateral-position/yaw feedback in
this integration. The inner balance gains are connected, but they are not yet
validated on the physical motorcycle.

The MCU C code is a reference safety policy with a host test. It must be wired
to the actual MCU HAL, physical normally-closed E-stop, contactor/brake GPIO,
CAN receive/transmit handlers, and an independent hardware watchdog before it
can be called hardware-complete.
