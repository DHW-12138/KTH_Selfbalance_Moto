import math
import struct
import pytest
from types import SimpleNamespace
from motorcycle_can_bridge.cubemars_protocol import (
    STEERING_ZERO_RAD, decode_state, motor_to_steering, position_command,
    position_velocity_command, steering_to_motor,
)
from motorcycle_can_bridge.can_transport import Parser, Transport


def test_position_encoding_and_limits():
    assert position_command(1, math.radians(10)) == (0x401, bytes.fromhex('000186a0'))
    assert position_command(1, math.radians(-10)) == (0x401, bytes.fromhex('fffe7960'))
    for value in (float('nan'), float('inf'), math.radians(36001)):
        with pytest.raises(ValueError): position_command(1, value)
    with pytest.raises(ValueError): position_command(-1, 0)


def test_position_velocity_encoding_and_limits():
    identifier, payload = position_velocity_command(1, math.radians(22.24))
    assert identifier == 0x601
    assert payload == bytes.fromhex('000364c00fa00fa0')
    with pytest.raises(ValueError): position_velocity_command(1, 0, 327680, 40000)
    with pytest.raises(ValueError): position_velocity_command(1, 0, 40000, -1)


def test_steering_zero_conversion():
    assert STEERING_ZERO_RAD == pytest.approx(math.radians(22.24))
    assert steering_to_motor(0.0) == pytest.approx(STEERING_ZERO_RAD)
    assert motor_to_steering(STEERING_ZERO_RAD) == pytest.approx(0.0)
    with pytest.raises(ValueError): steering_to_motor(float('nan'))


def test_extended_frame_transport_and_type_isolation():
    packets = []
    t = Transport.__new__(Transport)
    t.write = packets.append
    t.extended_data(0x01234567, bytes.fromhex('1122334455667788'))
    assert packets == [bytes.fromhex('aa e8 67 45 23 01 11 22 33 44 55 66 77 88 55')]
    p = Parser(include_extended=True)
    frame = bytes.fromhex('aa e8 01 29 00 00 00 64 03 f0 ff 9c fb 02 55')
    assert p.feed(frame[:7]) == []
    assert p.feed(frame[7:]) == [(0x2901, bytes.fromhex('00 64 03 f0 ff 9c fb 02'), True)]
    assert p.feed(bytes.fromhex('aa c1 01 03 01 55')) == [(0x301, b'\x01')]
    assert p.feed(bytes.fromhex('aa f0 01 29 00 00 55')) == []


def test_status_units_and_fault():
    state = decode_state(0x2901, struct.pack('>hhhbB', -100, 1008, -123, -5, 2), 1)
    assert state.position_rad == pytest.approx(math.radians(-10))
    assert state.velocity_rad_s == pytest.approx(math.tau / 6)
    assert state.current_a == pytest.approx(-1.23)
    assert state.temperature_c == -5 and state.fault == 2
    assert decode_state(0x2902, b'', 1) is None
    with pytest.raises(ValueError): decode_state(0x2901, b'123', 1)


def test_command_suppressed_until_enabled_fresh_and_in_range():
    import ast
    import time
    from pathlib import Path
    source = Path(__file__).parents[1] / 'motorcycle_can_bridge/bridge_node.py'
    tree = ast.parse(source.read_text())
    cls = next(x for x in tree.body if isinstance(x, ast.ClassDef) and x.name == 'CanBridge')
    env = dict(Node=object, time=time, math=math,
               position_velocity_command=position_velocity_command)
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), 'exec'), env)
    node = env['CanBridge'].__new__(env['CanBridge'])
    calls = []
    node.transport = SimpleNamespace(extended_data=lambda *args: calls.append(args))
    node.get_logger = lambda: SimpleNamespace(warning=lambda x: None, error=lambda x: None)
    node.steering_id = 1; node.io_error = None; node.steering_fault = 0
    node.steering_min = -.2; node.steering_max = .2; node.steering_timeout = .2
    node.steering_ratio = 1.; node.steering_offset = 0.; node.steering_sign = 1.
    node.last_steering_command_sequence = None
    node.last_safety_heartbeat = time.monotonic(); node.safety_timeout = .2
    node.safety_request = SimpleNamespace(emergency_stop=False, steering_enable=True)
    node.safety_state_last = time.monotonic()
    node.safety_state_decoded = SimpleNamespace(
        watchdog_alive=True, physical_estop_ok=True,
        emergency_stop_latched=False, interlocks_healthy=True,
        steering_enabled=True)
    node.steering_last = time.monotonic(); node.steering_allow = False
    sequence = 0
    def command(value, enabled=True, emergency_stop=False):
        nonlocal sequence
        sequence += 1
        return SimpleNamespace(sequence=sequence, position_rad=value, enabled=enabled,
                               emergency_stop=emergency_stop)
    node.steering_command(command(.1)); assert not calls
    node.steering_allow = True
    node.steering_command(command(.3)); assert not calls
    node.steering_command(command(float('nan'))); assert not calls
    node.steering_last -= 1
    node.steering_command(command(.1)); assert not calls
    node.steering_last = time.monotonic(); node.steering_fault = 2
    node.steering_command(command(.1)); assert not calls
    node.steering_fault = 0
    node.steering_speed_erpm = 40000.
    node.steering_acceleration_erpm_s2 = 40000.
    node.steering_command(command(.1)); assert calls == [position_velocity_command(1, .1, 40000., 40000.)]
