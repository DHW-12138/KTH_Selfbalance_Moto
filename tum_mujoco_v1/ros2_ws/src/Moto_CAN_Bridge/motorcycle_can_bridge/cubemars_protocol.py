"""CubeMars V3 servo protocol; motor output units, not vehicle steering."""
import math
import struct
from dataclasses import dataclass


# The measured mechanical straight-ahead position of the steering output is
# 22.24 degrees in the CubeMars motor coordinate system.  ROS and the bench
# tool expose steering relative to that position, while CAN frames continue to
# use the motor's absolute position coordinate.
STEERING_ZERO_DEG = 22.24
STEERING_ZERO_RAD = math.radians(STEERING_ZERO_DEG)
STEERING_DEFAULT_SPEED_ERPM = 40000.0
STEERING_DEFAULT_ACCELERATION_ERPM_S2 = 40000.0


def steering_to_motor(radians):
    """Convert a steering angle relative to straight ahead to motor angle."""
    if not math.isfinite(radians):
        raise ValueError('steering position must be finite')
    return radians + STEERING_ZERO_RAD


def motor_to_steering(radians):
    """Convert a CubeMars motor angle to steering angle relative to zero."""
    if not math.isfinite(radians):
        raise ValueError('motor position must be finite')
    return radians - STEERING_ZERO_RAD


def extended_id(function, device_id):
    if not isinstance(device_id, int) or not 0 <= device_id <= 255:
        raise ValueError('device ID must be 0..255')
    return (function << 8) | device_id


def position_command(device_id, radians):
    if not math.isfinite(radians):
        raise ValueError('position must be finite')
    degrees = math.degrees(radians)
    if not -36000 <= degrees <= 36000:
        raise ValueError('position outside protocol range')
    return extended_id(4, device_id), struct.pack('>i', int(degrees * 10000))


def position_velocity_command(device_id, radians,
                              speed_erpm=STEERING_DEFAULT_SPEED_ERPM,
                              acceleration_erpm_s2=STEERING_DEFAULT_ACCELERATION_ERPM_S2):
    """Build CubeMars CAN position-velocity-loop command (mode 6).

    Position is encoded in 0.0001 degrees.  Speed and acceleration are encoded
    in 10 ERPM and 10 ERPM/s^2 per int16 count, respectively.
    """
    if not math.isfinite(radians):
        raise ValueError('position must be finite')
    if (not math.isfinite(speed_erpm) or not math.isfinite(acceleration_erpm_s2)
            or speed_erpm < -327680 or speed_erpm > 327670
            or acceleration_erpm_s2 < 0 or acceleration_erpm_s2 > 327670):
        raise ValueError('speed or acceleration outside position-velocity protocol range')
    degrees = math.degrees(radians)
    if not -36000 <= degrees <= 36000:
        raise ValueError('position outside protocol range')
    position = int(round(degrees * 10000.0))
    speed = int(round(speed_erpm / 10.0))
    acceleration = int(round(acceleration_erpm_s2 / 10.0))
    return (extended_id(6, device_id),
            struct.pack('>ihh', position, speed, acceleration))


@dataclass(frozen=True)
class MotorState:
    position_rad: float
    velocity_rad_s: float
    current_a: float
    temperature_c: int
    fault: int


def decode_state(identifier, data, device_id, pole_pairs=21, gear_ratio=48.0):
    if identifier != extended_id(0x29, device_id):
        return None
    if len(data) != 8:
        raise ValueError('CubeMars status must be 8 bytes')
    if pole_pairs <= 0 or not math.isfinite(gear_ratio) or gear_ratio <= 0:
        raise ValueError('invalid motor parameters')
    position, speed, current, temperature, fault = struct.unpack('>hhhbB', data)
    return MotorState(math.radians(position * 0.1),
                      speed * 10.0 / pole_pairs / gear_ratio * math.tau / 60.0,
                      current * 0.01, temperature, fault)
