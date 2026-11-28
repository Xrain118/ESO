import numpy as np
import pytest

from tools.x500_recovery import recovery
from tools.x500_recovery import position_expiry_evidence
from types import SimpleNamespace


def test_causal_position_expiry_requires_the_recorded_boundary():
    sent = SimpleNamespace(timestamp_sample=160000, position_sample=100000,
                           position_valid=True, sent=True)
    rejected = SimpleNamespace(timestamp_sample=164000, position_sample=0,
                               position_valid=False, sent=False)
    rows = [sent, rejected]
    assert position_expiry_evidence(168000, 164000, 100000, rows, 124000, 60000)
    assert not position_expiry_evidence(168000, 164000, 100000, [], 124000, 60000)
    assert not position_expiry_evidence(168000, 164000, 100000, [sent], 124000, 60000)
    assert not position_expiry_evidence(168000, 164000, 100000, rows, 170000, 60000)
    assert not position_expiry_evidence(168000, 164000, 110000, rows, 124000, 60000)
    assert not position_expiry_evidence(168000, 164000, 100000, rows, 124000, 0)
    sent.position_valid = False
    assert not position_expiry_evidence(168000, 164000, 100000, rows, 124000, 60000)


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
