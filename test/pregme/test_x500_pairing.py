from types import SimpleNamespace as Row

import pytest

from tools.analyze_x500_pairing import check_pairing


def evidence():
    rows = []
    for i in range(102):
        t = 100000 + i * 10000
        rows.append(Row(timestamp_sample=t, position_sample=t, attitude_sample=t,
                        position_orientation_sample=t - 4000,
                        position_input_first=t - 10000, position_input_last=t - 10000,
                        attitude_input_first=t - 10000, attitude_input_last=t - 10000,
                        position_valid=True, attitude_valid=True, sent=True,
                        position_integrated=i > 0, attitude_integrated=i > 0,
                        position_dt_s=.01 if i else 0, attitude_dt_s=.01 if i else 0))
    return {"/eso/pregme/full_pairing": rows,
            "/fmu/out/vehicle_attitude": [Row(timestamp_sample=r.position_orientation_sample) for r in rows],
            "/fmu/out/pregme_allocation": [Row(timestamp=r.position_input_first) for r in rows]}


def test_complete_pairing_evidence_passes():
    data = evidence()
    stats = check_pairing(data, [r.timestamp_sample for r in data["/eso/pregme/full_pairing"]], 60000)
    assert stats["position_integrations"] == stats["attitude_integrations"] == 101


@pytest.mark.parametrize("corruption", ["future", "expired", "duplicate", "missing_effective_input"])
def test_pairing_evidence_rejects_corruption(corruption):
    data = evidence()
    row = data["/eso/pregme/full_pairing"][-1]
    if corruption == "future":
        row.position_orientation_sample = row.position_sample + 4000
        data["/fmu/out/vehicle_attitude"].append(Row(timestamp_sample=row.position_orientation_sample))
    elif corruption == "expired":
        row.position_input_last = row.position_sample - 60001
        row.position_input_first = row.position_input_last
    elif corruption == "duplicate":
        row.position_sample -= 10000
        row.position_orientation_sample -= 10000
        row.position_input_first -= 10000
        row.position_input_last -= 10000
    else:
        data["/fmu/out/pregme_allocation"].pop()
    with pytest.raises(AssertionError):
        check_pairing(data, [r.timestamp_sample for r in data["/eso/pregme/full_pairing"]], 60000)
