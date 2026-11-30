# Integration interface contract

This file is the single source of truth for names, message types, SI units,
QoS, timestamp meaning, and safety ownership on the `integration` branch.

## Naming and units

- Canonical ROS topic namespace: `/motorcycle/...`.
- Angles: radians (`rad`); angular rates: radians per second (`rad/s`).
- Linear speed: metres per second (`m/s`). Conversion to the legacy drive
  controller's `km/h` representation occurs only inside the CAN bridge.
- Timeouts and ages: seconds (`s`). MCU watchdog time uses its own monotonic
  millisecond counter and never depends on ROS or Linux time.
- `steering_joint` is the physical vehicle steering joint. Motor-shaft angle
  conversion is private to the CAN bridge and uses calibrated sign, ratio, and
  offset parameters.
- Support-wheel ADC counts remain raw because physical travel has not yet been
  calibrated.

## Timestamp contract

- All ROS `header.stamp` fields use the active ROS clock.
- IMU raw data is stamped immediately after the SPI sample is read. The EKF
  preserves that input stamp on fused outputs.
- CAN state messages are stamped at host reception/decoding time because the
  current MCU frames do not contain a synchronized source timestamp.
- Host command stamps are command creation time. `sequence` is the authoritative
  ordering signal; bridges must reject stale or out-of-order command leases.
- Safety decisions and freshness checks use local monotonic clocks. They do not
  subtract clocks from different machines.
- `SafetyState.heartbeat_round_trip_s` is measured by the host from sending a
  sequence to receiving the MCU state that acknowledges it; `-1` means that the
  matching host send record is unavailable. It is not an MCU clock reading.

Future MCU protocols may add a source timestamp, but it must be transported in
a separate field until a tested clock-synchronization scheme is available.

## QoS policy

| Class | Reliability | History/depth | Durability | Rationale |
| --- | --- | --- | --- | --- |
| High-rate sensor/state | best effort | keep last, sensor-data profile | volatile | Never block control on an old sample |
| Commands and safety lease | reliable | keep last 1 | volatile | Deliver the newest request; the independent watchdog handles loss |
| Mode/status/diagnostics | reliable | keep last 10 | volatile | Human-readable state and supervision |

No actuator is allowed to treat reliable ROS delivery as a safety guarantee.
It must additionally require a fresh sequence, a fresh host safety lease, and
the MCU-side hardware/interlock gates.

## Canonical topics

| Topic | Type | Rate | Units / meaning | QoS |
| --- | --- | ---: | --- | --- |
| `/motorcycle/imu/data_raw` | `sensor_msgs/Imu` | 100 Hz | raw gyro/acceleration, SI | sensor data |
| `/motorcycle/imu/data` | `sensor_msgs/Imu` | 100 Hz | EKF orientation plus bias-corrected rates, SI | sensor data |
| `/motorcycle/imu/gyro_bias_estimate` | `geometry_msgs/Vector3Stamped` | 100 Hz | EKF residual gyro bias, rad/s | sensor data |
| `/motorcycle/imu/attitude_status` | `std_msgs/String` | event/input rate | estimator health | reliable 10 |
| `/motorcycle/steering/state` | `sensor_msgs/JointState` | up to 100 Hz | `steering_joint`, rad and rad/s | sensor data |
| `/motorcycle/steering/command` | `motorcycle_interfaces/SteeringCommand` | 100 Hz | target joint position, rad | reliable 1 |
| `/motorcycle/speed/state` | `motorcycle_interfaces/SpeedState` | 20 Hz target | vehicle speed, m/s | sensor data |
| `/motorcycle/speed/command` | `motorcycle_interfaces/SpeedCommand` | 20 Hz | target vehicle speed, m/s | reliable 1 |
| `/motorcycle/support_wheel/position` | `motorcycle_interfaces/SupportWheelPosition` | 5 Hz poll | raw ADC count | sensor data |
| `/motorcycle/support_wheel/status` | `motorcycle_interfaces/SupportWheelStatus` | 5 Hz poll | retracted/intermediate/extended/fault | sensor data |
| `/motorcycle/support_wheel/command` | `motorcycle_interfaces/SupportWheelCommand` | 10 Hz | none/deploy/retract | reliable 1 |
| `/motorcycle/safety/heartbeat` | `motorcycle_interfaces/SafetyHeartbeat` | 50 Hz | expiring host-to-MCU safety lease | reliable 1 |
| `/motorcycle/safety/state` | `motorcycle_interfaces/SafetyState` | 20-50 Hz | MCU-owned latch and gates | sensor data |
| `/motorcycle/supervisor/mode` | `std_msgs/String` | 100 Hz | operating state | reliable 10 |
| `/motorcycle/balance/telemetry` | `std_msgs/Float64MultiArray` | 100 Hz | internal LQI diagnostics, not a safety input | reliable 10 |

Topic names do not carry units; message field names do. The only intentionally
untyped diagnostic vector is balance telemetry. It must not be used as a
control input.

## IMU-to-LQI data path

```text
IIM42652 SPI
  -> /motorcycle/imu/data_raw (sensor_msgs/Imu)
  -> imu_ekf (quaternion + gyro-bias error-state EKF)
  -> /motorcycle/imu/data (orientation quaternion + bias-corrected angular_velocity.x)
  -> balance_controller
       + /motorcycle/steering/state
       + /motorcycle/speed/state
       + /motorcycle/safety/state
       + /motorcycle/supervisor/mode
  -> /motorcycle/steering/command (SteeringCommand.position_rad)
  -> motorcycle_can_bridge
  -> calibrated steering motor coordinates
  -> MCU/actuator only when all safety gates are true
```

The EKF predicts orientation from the gyroscope, estimates residual gyro bias,
and updates roll/pitch from gravity only while acceleration magnitude is close
to 1 g. Yaw remains unobservable and drifts. The controller extracts vehicle
roll from the quaternion and roll rate from `angular_velocity.x`, applies the configured axis signs, interpolates the LQI
gain table by speed, integrates the steering-rate output to a bounded position
target, and publishes a disabled command whenever any input is stale or invalid.
The latest 20 Hz speed sample is held between updates.

`imu_ekf.validated_for_control` defaults to `false`. In that state the EKF
publishes useful bench outputs but marks orientation covariance unknown and
publishes an unvalidated status, so both supervisor and LQI reject arming. It
may be set to `true` only after mounted static and dynamic validation and noise
parameter identification.

## Safety authority and interlocks

The Raspberry Pi supervisor requests behavior; the MCU is the final authority.

The MCU must independently:

1. start with propulsion and steering disabled;
2. expire the host lease after 150 ms or less using its own monotonic timer;
3. latch the physical or commanded E-stop;
4. gate drive, steering, support-wheel motion, and brake outputs every cycle;
5. prevent support-wheel deployment above the configured low-speed threshold;
6. require low speed, deployed support wheels, a released physical E-stop,
   ready actuators, and `IDLE`/`SUPPORTED` before clearing the fault latch;
7. refresh a hardware watchdog only from the healthy fixed-rate safety task.

The reference CAN allocation is:

| CAN ID | Direction | Payload |
| --- | --- | --- |
| `0x080` | host -> MCU | versioned heartbeat, sequence, mode/gates, CRC-8/ATM |
| `0x081` | MCU -> host | watchdog, E-stop, interlocks, applied gates, fault bits, CRC-8/ATM |

The exact eight-byte layout is defined together in
`motorcycle_can_bridge/safety_protocol.py` and
`firmware/safety_watchdog/safety_watchdog.[ch]`.

## Physical validation gates

Before enabling steering or propulsion on the motorcycle:

1. calibrate mounted IMU bias, roll axis/sign, gravity direction, covariance,
   and dynamic attitude behavior;
2. identify and measure steering motor ID, joint-to-motor ratio, sign, offset,
   joint limits, rate limits, torque/current limits, and safe power-off state;
3. integrate the MCU reference policy with the real HAL and normally-closed
   physical E-stop circuit;
4. verify brake/contactor/support-wheel polarity with wheels off the ground;
5. inject Pi power loss, ROS process death, CAN loss/corruption, stale sequence,
   MCU reset, sensor timeout, and physical E-stop faults;
6. confirm all faults lead to the intended mechanical state before any LQI
   riding test;
7. begin with support wheels, a restraint, low speed, conservative current
   limits, and an independent human-accessible E-stop.

Passing the mock launch and unit tests proves software connectivity and policy
logic only. It does not prove motorcycle stability or physical safety.
