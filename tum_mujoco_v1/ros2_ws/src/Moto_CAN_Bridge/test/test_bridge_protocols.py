import math
import pytest
from motorcycle_can_bridge.can_transport import Parser, configuration, support_query, brake_frame, decode_brake_status
from motorcycle_can_bridge.speed_protocol import decode_speed_frame, SpeedError
from motorcycle_can_bridge.supportwheel_protocol import (
    decode_support_wheel_frame, SupportWheelPosition, SupportWheelStatus,
    SupportWheelError,
)


def test_stream_fragmentation_and_filtering():
    p = Parser()
    status = bytes.fromhex('45 01 1f 01 7c 04 2a 00')
    frame = b'\xaa\xc8\x01\x02' + status + b'\x55'
    assert p.feed(b'noise' + frame[:5]) == []
    assert p.feed(frame[5:] + support_query(4)) == [(0x201, status), (0x100, b'\x04\0\0')]
    # Extended data and standard RTR must never reach application decoders.
    assert p.feed(bytes.fromhex('aae1682900000055 aad1010255')) == []
    assert p.feed(b'\xaa\xc9junk' + frame) == [(0x201, status)]


def test_config_and_readonly_queries():
    c = configuration(500000)
    assert len(c) == 20 and c[:5] == bytes.fromhex('aa55120301')
    assert c[-1] == sum(c[2:-1]) & 255
    assert support_query(5) == bytes.fromhex('aac3000105000055')
    with pytest.raises(ValueError):
        support_query(2)


def test_speed_si_and_error():
    s = decode_speed_frame(0x201, bytes.fromhex('45011f017c042a00'))
    assert s.speed_mps == pytest.approx(325 / 36)
    assert s.wheel_rad_s == pytest.approx(287 * math.tau / 60)
    assert s.motor_rad_s == pytest.approx(1148 * math.tau / 60)
    assert s.throttle_ratio == .42
    assert decode_speed_frame(0x201, bytes.fromhex('ff0100')) == SpeedError(1)
    with pytest.raises(ValueError):
        decode_speed_frame(0x201, b'')


def test_support_variants():
    assert decode_support_wheel_frame(0x101, bytes.fromhex('109001')) == SupportWheelPosition(400)
    for state in SupportWheelStatus:
        assert decode_support_wheel_frame(0x101, bytes([0x11, int(state), 0])) == state
    assert decode_support_wheel_frame(0x101, bytes.fromhex('ff0300')) == SupportWheelError(3)
    for data in (b'', bytes.fromhex('110300'), bytes.fromhex('120000')):
        with pytest.raises(ValueError):
            decode_support_wheel_frame(0x101, data)
    assert decode_support_wheel_frame(0x201, b'') is None


def test_brake_wire_format_and_status_isolation():
    assert brake_frame(False) == bytes.fromhex('aa c1 00 03 00 55')
    assert brake_frame(True) == bytes.fromhex('aa c1 00 03 01 55')
    with pytest.raises(ValueError):
        brake_frame(1)
    parser = Parser()
    for value in (0, 1):
        frame = bytes.fromhex('aa c1 01 03') + bytes([value]) + b'\x55'
        assert parser.feed(frame) == [(0x301, bytes([value]))]
        assert decode_brake_status(0x301, bytes([value])) is bool(value)
    assert decode_brake_status(0x101, b'\x01') is None
    for data in (b'', b'\x02', b'\x00\x00'):
        with pytest.raises(ValueError):
            decode_brake_status(0x301, data)
