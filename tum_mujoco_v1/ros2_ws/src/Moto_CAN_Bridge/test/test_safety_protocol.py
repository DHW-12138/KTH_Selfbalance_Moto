from motorcycle_can_bridge.safety_protocol import (
    HEARTBEAT_ID, STATE_ID, PROTOCOL_VERSION, crc8, heartbeat_payload, decode_state,
)


def test_heartbeat_layout_and_crc():
    payload = heartbeat_payload(0x1234, 3, False, False, True, True, False)
    assert len(payload) == 8
    assert payload[:5] == bytes((PROTOCOL_VERSION, 0x34, 0x12, 3, 0x06))
    assert payload[-1] == crc8(payload[:-1])


def test_state_decode_and_crc_rejection():
    body = bytes((PROTOCOL_VERSION, 0x34, 0x12, 0xFD, 0x56, 0x34, 0x12))
    data = body + bytes((crc8(body),))
    state = decode_state(STATE_ID, data)
    assert state.sequence == 0x1234
    assert state.watchdog_alive and state.physical_estop_ok
    assert state.interlocks_healthy and state.drive_enabled
    assert state.steering_enabled and state.brake_applied
    assert state.support_motion_enabled
    assert state.fault_mask == 0x123456
    damaged = bytearray(data)
    damaged[4] ^= 1
    try:
        decode_state(STATE_ID, bytes(damaged))
        assert False, 'CRC error was accepted'
    except ValueError:
        pass


def test_unrelated_identifier_is_ignored():
    assert decode_state(HEARTBEAT_ID, b'12345678') is None
