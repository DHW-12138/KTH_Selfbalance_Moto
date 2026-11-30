import struct
from dataclasses import dataclass
from enum import IntEnum


SUPPORT_WHEEL_REPLY_ID = 0x101


@dataclass(frozen=True)
class SupportWheelPosition:
    position_adc: int


class SupportWheelStatus(IntEnum):
    INTERMEDIATE = 0
    RETRACTED = 1
    EXTENDED = 2


@dataclass(frozen=True)
class SupportWheelError:
    code: int


def decode_support_wheel_frame(
        can_id: int, data: bytes,
) -> SupportWheelPosition | SupportWheelStatus | SupportWheelError | None:
    if can_id != SUPPORT_WHEEL_REPLY_ID:
        return None
    if len(data) != 3:
        raise ValueError(f'Support-wheel reply must have 3 bytes, received {len(data)}')
    reply_type, value = struct.unpack('<BH', data)
    if reply_type == 0x10:
        return SupportWheelPosition(position_adc=value)
    if reply_type == 0x11:
        return SupportWheelStatus(value)
    if reply_type == 0xFF:
        return SupportWheelError(code=value)
    raise ValueError(f'Unknown support-wheel reply type: 0x{reply_type:02X}')
