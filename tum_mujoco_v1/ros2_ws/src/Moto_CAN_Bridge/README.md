# Integrated CAN bridge

`motorcycle_can_bridge` is the only ROS node allowed to own the Waveshare
USB-CAN-A serial port. It converts the canonical `/motorcycle/...` ROS
interfaces to the existing drive, support-wheel, CubeMars steering, brake, and
MCU safety CAN protocols.

The workspace-level interface contract and physical validation gates are in
`../../docs/INTEGRATION_INTERFACES.md`.

## Safety behavior

- The bridge sends STOP at startup and shutdown.
- Speed, steering, and support-wheel commands require a fresh supervisor lease
  and a fresh MCU state that confirms the corresponding applied output gate.
- Commands with stale/repeated sequence numbers are rejected.
- Speed and steering feedback, the host lease, the MCU state, and command age
  have independent timeouts.
- Any USB/serial failure closes the session and requires a node restart.
- Steering motion is disabled by default until an ID, limits, mapping, and
  `steering_allow_position_commands` are explicitly configured.
- The direct brake service is disabled by default. Even when enabled for a
  controlled bench test, brake release is rejected while MCU safety applies it.

ROS reliability is not treated as a safety mechanism. The MCU owns the final
watchdog, E-stop latch, brake, and actuator output gates.

## Canonical interfaces

Inputs:

```text
/motorcycle/safety/heartbeat
/motorcycle/speed/command
/motorcycle/steering/command
/motorcycle/support_wheel/command
```

Outputs:

```text
/motorcycle/safety/state
/motorcycle/speed/state
/motorcycle/steering/state
/motorcycle/support_wheel/position
/motorcycle/support_wheel/status
/motorcycle/brake/commanded_state
/diagnostics
```

CAN feedback messages carry host reception timestamps because the current
device frames have no synchronized source clock.

## Launch

The normal path is the full integration launch:

```bash
ros2 launch bike_bringup bringup.launch.py
```

For isolated bench work only:

```bash
ros2 launch motorcycle_can_bridge can_bridge.launch.py
```

Without supervisor heartbeats the bridge continuously requests the fault/STOP
state. Never launch two bridge instances against the same serial port.

## Remaining hardware work

The software decoders and safety protocol have host unit tests, but vehicle
operation still requires verification of the actual CAN IDs/firmware, bit rate,
feedback rates, physical E-stop wiring, brake and support-wheel polarity,
CubeMars mode, encoder reference, joint/motor ratio and sign, joint limits,
speed/current/torque limits, and safe power-off behavior.

The service write result only confirms that a serial packet was accepted; it
does not prove CAN delivery or mechanical actuation.
