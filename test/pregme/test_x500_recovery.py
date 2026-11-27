import numpy as np
import pytest

from tools.x500_recovery import recovery


def truth():
    stamps = np.arange(100000, 300001, 20000)
    q = np.tile([1., 0., 0., 0.], (len(stamps), 1))
    return dict(position_us=stamps, position=np.zeros((len(q), 6)), attitude_us=stamps, attitude=q)


def test_upright_landing_does_not_hide_earlier_overturn():
    data = truth()
    data["attitude"][5] = [0., 1., 0., 0.]
    data["attitude"][-1] *= -1
    result = recovery(data, 100000, 140000, 290000)
    assert result["upright_landing"] and not result["remained_upright"]
    assert result["peak_tilt_deg"] == 180


@pytest.mark.parametrize("channel", ["position", "attitude"])
def test_incomplete_truth_cannot_pass(channel):
    data = truth()
    data[channel + "_us"] = data[channel + "_us"][:-2]
    data[channel] = data[channel][:-2]
    with pytest.raises(ValueError, match="coverage"):
        recovery(data, 100000, 140000, 290000)
