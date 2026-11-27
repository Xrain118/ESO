"""Stage 4 causal pairing assertions; never changes the legacy T12 contract."""


def check_pairing(data, command_stamps, tolerance, minimum_integrations=100):
    rows = data["/eso/pregme/full_pairing"]
    assert rows, "Missing per-control pairing evidence"
    sent = [r for r in rows if r.sent]
    assert [r.timestamp_sample for r in sent] == command_stamps
    attitudes = {m.timestamp_sample for m in data["/fmu/out/vehicle_attitude"]}
    allocations = {m.timestamp for m in data["/fmu/out/pregme_allocation"]}
    previous = {"position": None, "attitude": None}
    integrated = {"position": set(), "attitude": set()}
    maximum_age = 0
    for row in sent:
        assert row.position_valid and row.attitude_valid
        assert row.position_orientation_sample in attitudes
        assert 0 <= row.position_sample - row.position_orientation_sample <= tolerance
        for channel in previous:
            stamp = getattr(row, channel + "_sample")
            first = getattr(row, channel + "_input_first")
            last = getattr(row, channel + "_input_last")
            did_integrate = getattr(row, channel + "_integrated")
            assert 0 <= row.timestamp_sample - stamp <= tolerance
            assert 0 < first <= last <= stamp
            assert stamp - last <= tolerance
            maximum_age = max(maximum_age, stamp - last)
            if did_integrate:
                assert stamp not in integrated[channel], "Duplicate integration"
                integrated[channel].add(stamp)
                assert previous[channel] is not None
                assert first <= previous[channel] <= stamp
                assert previous[channel] - first <= tolerance
                assert first in allocations and last in allocations, "Unconfirmed effective input"
                assert abs(getattr(row, channel + "_dt_s") - (stamp - previous[channel]) * 1e-6) < 1e-9
            if previous[channel] != stamp:
                previous[channel] = stamp
    if minimum_integrations:
        assert len(integrated["position"]) > minimum_integrations
        assert len(integrated["attitude"]) > minimum_integrations
    return {"pairing_samples": len(sent), "future_pairings": 0, "expired_valid_pairings": 0,
            "duplicate_integrations": 0, "max_input_age_us": maximum_age,
            "position_integrations": len(integrated["position"]),
            "attitude_integrations": len(integrated["attitude"])}
