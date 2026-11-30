import math
import pytest
from iim42652_gyro.filtering import GyroLowPass


def test_first_sample_and_axis_independence():
    f = GyroLowPass(cutoff_hz=10)
    assert f.update((1, -2, 3), 0) == (1, -2, 3)
    result = f.update((2, -2, 3), 0.01)
    assert result == pytest.approx((1 + 1-math.exp(-2*math.pi*10*0.01), -2, 3))


def test_step_response_with_irregular_intervals():
    f = GyroLowPass(cutoff_hz=2)
    f.update((0, 0, 0), 0)
    for t in (0.003, 0.019, 0.021, 0.05):
        result = f.update((1, -1, 2), t)
    response = 1-math.exp(-2*math.pi*2*0.05)
    assert result == pytest.approx((response, -response, 2*response))


def test_disabled_passthrough():
    f = GyroLowPass(enabled=False)
    for i in range(5):
        value = (i, -i, 0)
        assert f.update(value, i*0.01) == value


def test_reset_gap_and_nonincreasing_time():
    f = GyroLowPass()
    f.update((0, 0, 0), 0)
    assert f.update((1, 2, 3), 1) == (1, 2, 3)
    assert f.update((3, 2, 1), 1) == (3, 2, 1)
    assert f.update((4, 5, 6), 0) == (4, 5, 6)
    f.reset()
    assert f.update((8, 9, 10), 0.01) == (8, 9, 10)


def test_frequency_attenuation():
    # At 100 Hz sampling, the 5 Hz filter should attenuate 30 Hz substantially
    # more than 1 Hz, without distorting a steady input.
    def rms(frequency):
        f = GyroLowPass(cutoff_hz=5)
        output = []
        for i in range(1000):
            value = math.sin(2*math.pi*frequency*i/100)
            y = f.update((value, 0, 0), i/100)[0]
            if i >= 100:
                output.append(y)
        return math.sqrt(sum(v*v for v in output)/len(output))
    assert rms(1) > 0.65
    assert rms(30) < 0.2


@pytest.mark.parametrize('kwargs', [
    {'cutoff_hz': 0}, {'cutoff_hz': float('nan')}, {'cutoff_hz': 50},
    {'odr_hz': 0}, {'max_dt': -1}, {'enabled': 'false'},
])
def test_reject_invalid_settings(kwargs):
    with pytest.raises(ValueError):
        GyroLowPass(**kwargs)


def test_invalid_input_does_not_corrupt_history():
    f = GyroLowPass()
    f.update((1, 2, 3), 0)
    with pytest.raises(ValueError):
        f.update((float('nan'), 0, 0), 0.01)
    assert f.value == (1, 2, 3)
