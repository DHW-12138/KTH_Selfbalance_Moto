# Independent CAN bench tool

This tool uses the Waveshare USB-CAN-A adapter exclusively and does not start ROS or the vehicle supervisor. Stop the ROS bridge and any other adapter process before use. The adapter receives its CAN configuration when the tool connects; a serial write or CAN ACK is not proof of execution. The tool is for a secured bench and does not provide a safety interlock, active braking, periodic heartbeat, watchdog, automatic stop on exit, or controller fault supervision. `speed set` can remain active on the Teensy after the tool exits or the link fails. `speed stop` is zero throttle/coast, not braking. Confirm actual firmware, CAN IDs, wiring, actuator isolation and independent safety provisions before movement.

Build with colcon and source the workspace, then run:

```bash
ros2 run motorcycle_can_bridge can_bench --port /dev/serial/by-id/YOUR_ADAPTER
```

Or without ROS (requires Python pyserial):

```bash
PYTHONPATH=/path/to/Moto_CAN_Bridge python3 -m motorcycle_can_bridge.can_bench --port /dev/serial/by-id/YOUR_ADAPTER
```

Use `help` for commands. By default the program can listen, request speed/support feedback, and send speed/wheel stop commands. It does not automatically transmit those commands. CubeMars `steering status 1` listens for feedback from drive ID 1; it does not request feedback or enable the motor. Configure the correct device's periodic feedback separately. The decoder assumes V3, 21 pole pairs and 48:1. Status is raw motor output, not calibrated vehicle steering angle.

Bench motion requires starting with `--enable-motion`. For a speed set command, `--max-speed-kmh` must be specified. For `steering move`, `--steering-min-deg` and `--steering-max-deg` must both be specified in verified steering-relative coordinates. Steering uses CubeMars CAN position-velocity mode (control ID `0x06`) with a fixed motor zero of 22.24 degrees, 40000 ERPM and 40000 ERPM/s^2 by default. These bounds do not limit torque. Motor CAN ID, zero point, direction and firmware must be independently verified. Commands are sent once and no periodic resend is performed. `brake apply/release` maps to Teensy 0x300 binary command and 0x301 indicates the servo command issued, not physical actuation. `wheel extend/retract` uses 0x100 and requires compatible, independently tested support firmware. If brake still uses old IDs 0x100/0x101 do not use the devices on the same bus.

Test a safe, isolated setup, monitor feedback and maintain a separate reliable means to stop the equipment. On lost adapter access the tool cannot send any stop.
