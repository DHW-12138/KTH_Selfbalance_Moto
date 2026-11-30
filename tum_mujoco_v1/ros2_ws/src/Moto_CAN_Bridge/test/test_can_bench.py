import math
import pytest
from motorcycle_can_bridge.can_bench import build_command, describe_frame


def test_existing_protocols_and_gates():
    assert build_command(['speed','status'])[0] == bytes.fromhex('aa c3 00 02 02 00 00 55')
    assert build_command(['speed','stop'])[0] == bytes.fromhex('aa c3 00 02 00 00 00 55')
    assert build_command(['wheel','position'])[0] == bytes.fromhex('aa c3 00 01 04 00 00 55')
    assert build_command(['wheel','stop'])[0] == bytes.fromhex('aa c3 00 01 00 00 00 55')
    with pytest.raises(ValueError): build_command(['brake','apply'])
    assert build_command(['brake','apply'],True)[0] == bytes.fromhex('aa c1 00 03 01 55')
    assert build_command(['wheel','extend'],True)[0] == bytes.fromhex('aa c3 00 01 02 00 00 55')
    assert build_command(['speed','set','5'],True,10)[0] == bytes.fromhex('aa c3 00 02 01 32 00 55')
    with pytest.raises(ValueError): build_command(['speed','set','11'],True,10)
    with pytest.raises(ValueError): build_command(['speed','set','nan'],True,10)


def test_steering_and_replies():
    assert build_command(['steering','status','0x01'])[0] is None
    # Bench angles are relative to the fixed 22.24 degree straight-ahead zero.
    assert build_command(['steering','move','1','10'],True,None,(-15,15))[0] == bytes.fromhex('aa e8 01 06 00 00 00 04 eb 60 0f a0 0f a0 55')
    with pytest.raises(ValueError): build_command(['steering','move','1','16'],True,None,(-15,15))
    with pytest.raises(ValueError): build_command(['steering','move','1','2'],True)
    assert 'motor target 22.24' in build_command(['steering','move','1','0'],True,None,(-15,15))[1]
    assert 'not physical confirmation' in describe_frame((0x301,b'\x01'))
    assert 'invalid frame' in describe_frame((0x101,b'\x01'))
