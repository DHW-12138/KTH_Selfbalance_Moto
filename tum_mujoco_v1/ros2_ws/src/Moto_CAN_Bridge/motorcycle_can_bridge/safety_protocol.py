"""Versioned 8-byte CAN protocol for the independent MCU safety lease."""
from dataclasses import dataclass

HEARTBEAT_ID = 0x080
STATE_ID = 0x081
PROTOCOL_VERSION = 1

FLAG_ESTOP = 1 << 0
FLAG_DRIVE_ENABLE = 1 << 1
FLAG_STEERING_ENABLE = 1 << 2
FLAG_SUPPORT_MOTION_ENABLE = 1 << 3
FLAG_RESET_FAULT = 1 << 4

STATE_WATCHDOG_ALIVE = 1 << 0
STATE_ESTOP_LATCHED = 1 << 1
STATE_PHYSICAL_ESTOP_OK = 1 << 2
STATE_INTERLOCKS_HEALTHY = 1 << 3
STATE_DRIVE_ENABLED = 1 << 4
STATE_STEERING_ENABLED = 1 << 5
STATE_BRAKE_APPLIED = 1 << 6
STATE_SUPPORT_MOTION_ENABLED = 1 << 7


def crc8(data: bytes) -> int:
    """CRC-8/ATM (polynomial 0x07, initial value 0)."""
    value = 0
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = ((value << 1) ^ 0x07) & 0xFF if value & 0x80 else (value << 1) & 0xFF
    return value


def heartbeat_payload(sequence: int, mode: int, emergency_stop: bool, reset_fault: bool,
                      drive_enable: bool, steering_enable: bool,
                      support_motion_enable: bool) -> bytes:
    if not 0 <= sequence <= 0xFFFFFFFF or not 0 <= mode <= 5:
        raise ValueError('Invalid safety sequence or mode')
    flags = (FLAG_ESTOP if emergency_stop else 0)
    flags |= FLAG_DRIVE_ENABLE if drive_enable else 0
    flags |= FLAG_STEERING_ENABLE if steering_enable else 0
    flags |= FLAG_SUPPORT_MOTION_ENABLE if support_motion_enable else 0
    flags |= FLAG_RESET_FAULT if reset_fault else 0
    # The CAN lease uses the low 16 bits. The ROS message retains the full counter.
    body = bytes((PROTOCOL_VERSION, sequence & 0xFF, (sequence >> 8) & 0xFF,
                  mode, flags, 0, 0))
    return body + bytes((crc8(body),))


@dataclass(frozen=True)
class DecodedSafetyState:
    sequence: int
    watchdog_alive: bool
    emergency_stop_latched: bool
    physical_estop_ok: bool
    interlocks_healthy: bool
    drive_enabled: bool
    steering_enabled: bool
    support_motion_enabled: bool
    brake_applied: bool
    fault_mask: int


def decode_state(identifier: int, data: bytes):
    if identifier != STATE_ID:
        return None
    if len(data) != 8 or data[0] != PROTOCOL_VERSION or crc8(data[:7]) != data[7]:
        raise ValueError('Invalid safety-state version, length, or CRC')
    flags = data[3]
    return DecodedSafetyState(
        sequence=data[1] | (data[2] << 8),
        watchdog_alive=bool(flags & STATE_WATCHDOG_ALIVE),
        emergency_stop_latched=bool(flags & STATE_ESTOP_LATCHED),
        physical_estop_ok=bool(flags & STATE_PHYSICAL_ESTOP_OK),
        interlocks_healthy=bool(flags & STATE_INTERLOCKS_HEALTHY),
        drive_enabled=bool(flags & STATE_DRIVE_ENABLED),
        steering_enabled=bool(flags & STATE_STEERING_ENABLED),
        support_motion_enabled=bool(flags & STATE_SUPPORT_MOTION_ENABLED),
        brake_applied=bool(flags & STATE_BRAKE_APPLIED),
        fault_mask=data[4] | (data[5] << 8) | (data[6] << 16),
    )
