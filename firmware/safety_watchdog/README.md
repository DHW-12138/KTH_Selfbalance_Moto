# MCU-independent safety watchdog

This directory is a target-independent C state machine for the STM32/Teensy
safety layer. It uses a monotonic MCU millisecond tick and does not depend on
ROS, Linux, or the Raspberry Pi clock.

Integration requirements:

- Call `hk_safety_accept_heartbeat()` for standard CAN ID `0x080` only after
  the adapter/MCU CAN driver has validated DLC 8.
- Call `hk_safety_step()` from a fixed-rate MCU task (recommended 1 kHz).
- Wire `physical_estop_ok` to a fail-safe, normally-closed physical circuit.
- Apply returned output gates in the same cycle, after all normal commands.
- Transmit `hk_safety_encode_state()` on CAN ID `0x081` at 20-50 Hz.
- Keep propulsion disabled at boot. A reset requires a fresh heartbeat, the
  physical E-stop released, low speed, support wheels deployed, and IDLE or
  SUPPORTED mode.

Heartbeat `0x080`, DLC 8:

```text
byte 0  protocol version
byte 1  sequence low
byte 2  sequence high
byte 3  requested mode
byte 4  bit0 E-stop, bit1 drive, bit2 steering, bit3 support motion,
        bit4 reset fault
byte 5  reserved (zero)
byte 6  reserved (zero)
byte 7  CRC-8/ATM over bytes 0..6
```

State `0x081`, DLC 8:

```text
byte 0  protocol version
byte 1  accepted sequence low
byte 2  accepted sequence high
byte 3  bit0 watchdog fresh, bit1 E-stop latched, bit2 physical E-stop OK,
        bit3 interlocks healthy, bit4 drive applied, bit5 steering applied,
        bit6 brake applied, bit7 support motion applied
byte 4  fault mask bits 0..7
byte 5  fault mask bits 8..15
byte 6  fault mask bits 16..23
byte 7  CRC-8/ATM over bytes 0..6
```

Drive is permitted in `ARMING` (accelerating while supported) and `BALANCING`.
Steering is permitted in `ARMING`, `BALANCING`, and `LANDING`. Support-wheel
motion is never permitted in `BALANCING`, and automatic fault deployment is
requested only below the configured low-speed threshold.

The reference policy deploys support wheels after a fault only below the
configured speed threshold. It never deploys them at riding speed. Final brake
polarity, contactor behavior, steering safe state, GPIO mapping, independent
hardware watchdog, and bootloader behavior must be implemented in the actual
target HAL and validated by power-loss and CAN-loss fault injection.

Host test:

```bash
cc -std=c11 -Wall -Wextra -Werror safety_watchdog.c test_safety_watchdog.c -o test_safety_watchdog
./test_safety_watchdog
```
