"""M9-D1.1. Independent checks against raw archive, physics and malformed inputs."""

import csv
from pathlib import Path

import numpy as np
import pytest

from tools.calibration import inertia, logs, power, profile, streams, trace
from tools.calibration import uncertainty as u
from tools.calibration.__main__ import simulation
from tools.calibration.common import G, load, save, write
from tools.calibration.streams import A, H, S, T, W

FIX = Path(__file__).resolve().parents[1] / "fixtures"
Q = load(FIX / "quad.json")
P = load(FIX / "test_only.json")
E = load(FIX / "quad_errors.json")["errors"]
# Closed-form X allocation independent of the PX4 implementation.
MIX = np.zeros((4, 6))
MIX[:, 0] = np.array([-1, 1, 1, -1]) / np.sqrt(2)
MIX[:, 1] = np.array([1, -1, 1, -1]) / np.sqrt(2)
MIX[:, 2] = [1, 1, -1, -1]
MIX[:, 5] = -1


def test_t10_raw_order_oracle(tmp_path):
    r = trace.trace(tmp_path, *simulation())
    assert (r["compared"], r["gyro_compared"], r["mismatches"]) == (15529, 7986, 70)
    assert r["delta_4000_us"] == 33 and r["delta_-4000_us"] == 36 and r["delta_-8000_us"] == 1
    assert r["swap_reproduced"] == 70 and r["matching_changed_by_swap"] == 7916
    assert (r["probe_bag"], r["probe_node"], r["probe_absent"]) == (33, 36, 1)
    assert r["unmatched_by_reason"] == dict(no_gyro=51, no_replay_pair=3)
    with (tmp_path / "mismatches.csv").open(encoding="utf-8-sig") as f:
        rows = list(csv.DictReader(f))
    assert len({row["gyro_us"] for row in rows}) == 70
    for row in rows:
        assert int(row["bag_torque_us"]) == int(row["cpp_bag_us"])
        assert int(row["status_torque_us"]) == int(row["cpp_swap_us"])
        assert (int(row["torque_minus_gyro_ns"]) < 0) == (row["bag_torque_us"] == row["gyro_us"])


def test_order_counterfactual_never_swaps_different_stamps():
    ev = [(11, "T", 10), (12, "W", 10), (13, "T", 11), (14, "W", 12)]
    assert trace.swapped(ev) == [(11, "W", 10), (12, "T", 10), *ev[2:]]
    assert trace.swapped(trace.swapped(ev)) == ev


def test_thrust_exact_bounds_and_shared_mass():
    r = u.thrust_bounds(2, 0.5, 0.02, 0.01)
    corners = [m * G / h for m in (1.98, 2.02) for h in (0.49, 0.51)]
    assert r["range_si"] == pytest.approx([min(corners), max(corners)])
    assert r["acceleration_per_unit_range"] == pytest.approx([G / 0.51, G / 0.49])
    assert u.thrust_bounds(2, 0.5, 0.1, 0)["acceleration_per_unit_range"] == [G / 0.5] * 2
    assert u.thrust_bounds(2, 0.5, 0, 0)["error_si"] == 0


@pytest.mark.parametrize(
    "dm,dh", [(-1, 0), (2, 0), (0, 0.5), (0, -0.02), (True, 0.01), (float("inf"), 0)]
)
def test_invalid_bounds(dm, dh):
    with pytest.raises(ValueError):
        u.thrust_bounds(2, 0.5, dm, dh)


def test_si_uncertainty_missing_or_conflicting(tmp_path):
    save(tmp_path / "si.json", {"A01": {"error_si": 0.04}, "B11": {"error_si": None}})
    r = u.propagate(tmp_path, {}, {}, 1, 0.5, None, {})
    assert r["thrust"] is None
    with pytest.raises(ValueError, match="冲突"):
        u.propagate(tmp_path, {"errors": {"mass_kg": 0.002}}, {}, 1, 0.5, None, {})


def test_tensor_physics_and_zero_width():
    j = np.diag([2.0, 3.0, 4.0])
    r = u.tensor_intervals(j, [0] * 6)
    np.testing.assert_array_equal(r["principal_95"], [[2, 3, 4]] * 2)
    r = u.tensor_intervals(j, [0, 0, 0, 0, 0, 8])
    assert r["invalid_samples"] > 0 and r["principal_95"] is None
    with pytest.raises(ValueError):
        u.tensor_intervals(j, [0] * 3)


def test_component_error_too_large():
    with pytest.raises(ValueError):
        inertia.components([dict(Q["parts"][0], bounds={"mass": 1.0}), *Q["parts"][1:]])


def propagate_curve(errors):
    e = {k: u.width(v, u.SHAPES.get(k, ())) for k, v in errors.items()}
    model = power.fit(Q["points"][:9], Q["curve"])
    return u.power_intervals(1.6, 0.5, Q["motors"], MIX, [dict(model, rotor="all")], 0, [0] * 3, e, {})


def test_shared_fit_not_four_draws(monkeypatch):
    monkeypatch.setattr(u, "N", 100)
    errors = {k: np.zeros_like(v) for k, v in E.items()}
    errors["common_thrust_scale"] = 0.02
    r = propagate_curve(errors)
    assert not r["rejected"]
    assert np.array_equal(r["marginal_95"][1], r["marginal_95"][2])
    # y = scale * F(x) gives exactly the same shape parameter.
    np.testing.assert_allclose(r["marginal_95"][-1], [0.4, 0.4], atol=1e-12)
    assert r["marginal_95"][1][0] < 0.48 * ((1.6 * G / 4 - 0.2) / 0.4) < r["marginal_95"][1][1]
    np.testing.assert_array_equal(r["covariance"], propagate_curve(errors)["covariance"])


def test_missing_yaw_error_and_rejected_draws(monkeypatch):
    monkeypatch.setattr(u, "N", 100)
    errors = E.copy()
    errors.pop("reaction_Nm")
    r = propagate_curve(errors)
    assert r["marginal_95"][3] is None and r["marginal_95"][1] is not None
    assert "D_Y" not in r["covariance_columns"]
    r = propagate_curve(dict(E, thrust_N=2))
    assert r["rejected"] and r["marginal_95"] is None
    assert propagate_curve({})["marginal_95"] is None


@pytest.mark.parametrize(
    "key,value",
    [
        ("voltage", 0),
        ("thrust", np.nan),
        ("thrust", True),
        ("reaction", np.inf),
        ("current", -1),
        ("omega", -1),
        ("drive", 900),
    ],
)
def test_abnormal_curve(key, value):
    points = [dict(p) for p in Q["points"][:9]]
    points[2][key] = value
    with pytest.raises(ValueError):
        power.fit(points, Q["curve"])


def test_zero_rpm_shaft_power():
    p = Q["points"][0].copy()
    p.pop("reaction")
    p.update(omega=0, power=10)
    with pytest.raises(ValueError):
        power.fit([p, *Q["points"][1:9]], dict(Q["curve"], power_type="shaft"))


@pytest.mark.parametrize(
    "body",
    [
        "topic,timestamp,timestamp\nvehicle_attitude,1,2",
        "topic,timestamp,xyz[0],xyz[2]\nvehicle_angular_velocity,1,0,0",
        "topic,timestamp\nvehicle_angular_velocity,100.1",
        "topic,timestamp,voltage_v\nbattery_status,102,NaN",
        "topic,timestamp\nvehicle_attitude,1,extra",
        "topic,timestamp\nmade_up,1",
    ],
)
def test_csv_reject(tmp_path, body):
    f = tmp_path / "err.csv"
    write(f, body)
    with pytest.raises(ValueError):
        list(streams.csv_events(f))


def test_preserve_integer_us(tmp_path):
    f = tmp_path / "exact.csv"
    write(
        f,
        "topic,timestamp,timestamp_sample\nvehicle_angular_velocity,9007199254740993,9007199254740993",
    )
    event = next(streams.csv_events(f))
    assert event[1] == event[2] == 9007199254740993


def test_duplicate_yaml(tmp_path):
    f = tmp_path / "bad.yaml"
    write(f, "pregme_control:\n  ros__parameters:\n    mode: 1\n    mode: 0\n")
    with pytest.raises(ValueError, match="重复"):
        profile.read(f)


def event(k, t, v=None, now=None):
    return k, t, t, now or t, {"xyz": v if v is not None else [0, 0, 0]}


@pytest.mark.parametrize("offset,success", [(0, True), (60000, True), (60001, False), (-1, False)])
def test_pair_boundaries(tmp_path, offset, success):
    t = 1000000
    r = logs.analyze([event(T, t - offset), event(W, t, now=t + 100)], P, tmp_path)
    assert r["pairs"] == int(success)


def test_duplicate_does_not_replace(tmp_path):
    r = logs.analyze([event(T, 100), event(T, 100, [1, 1, 1]), event(W, 200)], P, tmp_path)
    assert r["issues"]["重复"] == 1
    with (tmp_path / "pairs.csv").open(encoding="utf-8-sig") as f:
        assert float(next(csv.DictReader(f))["known_x"]) == 0


def test_reject_stale_previous(tmp_path):
    r = logs.analyze(
        [event(T, 10000), event(W, 10000), event(T, 30000, now=160001), event(W, 30000, now=160001)],
        P,
        tmp_path,
    )
    assert r["issues"]["上一保持样本超龄"] == 1
    with (tmp_path / "pairs.csv").open(encoding="utf-8-sig") as f:
        assert [x["init"] for x in csv.DictReader(f)] == ["1", "1"]


def test_invalid_log_arrays_and_mode_status(tmp_path):
    ev = [
        event(T, 10, [0, np.nan, 0]),
        event(W, 11, [0, 0, True]),
        (
            A,
            15,
            15,
            15,
            dict(
                unallocated_torque=[0, 0, 0],
                unallocated_thrust=[0, 0, 0],
                actuator_saturation=[0, 0, 0, 3],
            ),
        ),
        (
            H,
            20,
            20,
            20,
            dict(
                active_mode=1,
                input_valid=True,
                fault_flags=0,
                attitude_eso_status=1,
                attitude_eso_timestamp_sample=18,
                attitude_eso_torque_timestamp_sample=19,
                attitude_eso_dt_s=0.01,
                attitude_eso_disturbance_hat_frd_rad_s2=[0, 0, 0],
            ),
        ),
    ]
    r = logs.analyze(ev, P, tmp_path)
    assert r["pairs"] == r["status_comparisons"] == 0
    assert r["saturation_frames"] is None
    assert r["issues"]["状态配对戳或积分周期非法"] == 1


def test_sync_loss_needs_two_fresh_samples(tmp_path):
    def sync(t, rtt=9000):
        return (
            S,
            t,
            t,
            t,
            dict(
                source_protocol=2,
                remote_timestamp=t,
                observed_offset=-500,
                estimated_offset=-500,
                round_trip_time=rtt,
            ),
        )

    events = [
        sync(1000000),
        sync(1100000),
        event(T, 1100100),
        sync(1200000, 10000),
        sync(1300000),
        event(T, 1300100),
        event(W, 1300100),
        sync(1400000),
        event(W, 1400100),
        event(T, 1400200),
        event(W, 1400200),
    ]
    r = logs.analyze(events, P, tmp_path, require_sync=True)
    assert r["pairs"] == 1 and r["issues"]["无可信对时"] == 2 and r["issues"]["对时异常"] == 1


def test_component_evidence_merge():
    si = {
        "C01." + k: {"error_si": v}
        for k, v in dict(mass=0.001, x=0.002, y=0.003, z=0.004, dimensions=[0.01, 0.01, 0.01]).items()
    }
    shape = {"shape": "box", "to_frd": np.eye(3)}
    b = u.component_evidence("C01", shape, si)["bounds"]
    assert b == dict(mass=0.001, position=[0.002, 0.003, 0.004], dimensions=[0.01, 0.01, 0.01])
    with pytest.raises(ValueError, match="冲突"):
        u.component_evidence("C01", dict(shape, bounds={"mass": 0.1}), si)
    del si["C01.z"]
    assert "bounds" not in u.component_evidence("C01", shape, si)


def test_si_tensor_and_mass(tmp_path):
    fields = ["A01", "B11", "B01", "B02", "B03", "B04a", "B04b", "B04c"]
    save(
        tmp_path / "si.json",
        {k: dict(error_si=v) for k, v in zip(fields, [0.005, 0.01] + [0.0001] * 6)},
    )
    result = u.propagate(
        tmp_path,
        {},
        dict(workbook_inertia=inertia.assess(np.diag([0.01, 0.02, 0.025]))),
        2,
        0.5,
        None,
        {},
    )
    assert result["inertia"]["invalid_samples"] == 0
    assert result["thrust"]["range_si"] == pytest.approx([1.995 * G / 0.51, 2.005 * G / 0.49])


def test_partial_power_error_yaw_unknown(monkeypatch):
    monkeypatch.setattr(u, "N", 40)
    ps = [dict(p, power=p["omega"] * p["reaction"]) for p in Q["points"][:9]]
    for p in ps:
        del p["reaction"]
    f = dict(power.fit(ps, dict(Q["curve"], power_type="shaft")), rotor="all")
    e = {k: u.width(v, u.SHAPES.get(k, ())) for k, v in E.items()}
    e["power_W"] = 0.001
    result = u.power_intervals(1.6, 0.5, Q["motors"], MIX, [f], 0, [0] * 3, e, {})
    assert result["missing"] == ["omega_rad_s"]
    assert result["marginal_95"][3] is None
    e["omega_rad_s"] = 0.5
    result = u.power_intervals(1.6, 0.5, Q["motors"], MIX, [f], 0, [0] * 3, e, {})
    assert result["marginal_95"][3] is not None


def test_invalid_component_shape_error():
    with pytest.raises(ValueError):
        u.width([0.1, 0.1], (3,))
    with pytest.raises(ValueError):
        u.width([0.1, 0.1, False], (3,))
