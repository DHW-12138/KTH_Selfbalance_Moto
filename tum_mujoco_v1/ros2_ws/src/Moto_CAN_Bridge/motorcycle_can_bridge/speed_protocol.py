import math
import struct
from dataclasses import dataclass


SPEED_REPLY_ID = 0x201


@dataclass(frozen=True)
class SpeedState:
    """Speed feedback in SI units."""

    speed_mps: float
    wheel_rad_s: float
    motor_rad_s: float
    throttle_ratio: float


@dataclass(frozen=True)
class SpeedError:
    """Error from speed controller feedback."""

    code: int


def decode_speed_frame(can_id: int, data: bytes) -> SpeedState | SpeedError | None:
    """Decode one speed-controller CAN data frame."""
    if can_id != SPEED_REPLY_ID:
        return None
    if len(data) == 8:
        speed_x10, wheel_rpm, motor_rpm, throttle, _reserved = struct.unpack(
            '<HHHBB', data)
        if throttle > 100:
            raise ValueError(f'Throttle value out of range: {throttle}')
        return SpeedState(
            speed_mps=speed_x10 / 36.0,
            wheel_rad_s=wheel_rpm * math.tau / 60.0,
            motor_rad_s=motor_rpm * math.tau / 60.0,
            throttle_ratio=throttle / 100.0,
        )
    if len(data) == 3:
        command, error_code = struct.unpack('<BH', data)
        if command != 0xFF:
            raise ValueError(f'Invalid speed frame: 0x{command:02X}')
        return SpeedError(code=error_code)
    raise ValueError(f'Speed reply must have 8 or 3 bytes, received {len(data)}')
