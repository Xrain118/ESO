"""Independent physics, derivative and pinned T10 replay checks for D2."""

import numpy as np
import pytest

from tools.calibration import replay, trace
from tools.calibration import sensitivity as s
from tools.calibration.__main__ import simulation
from tools.calibration.common import D0, G, load

H = load(s.HERE / "fixtures/test_only.json")
Q = load(s.HERE / "fixtures/quad.json")


@pytest.fixture(scope="module")
def engine(tmp_path_factory):
    return replay.Engine(tmp_path_factory.mktemp("d2_core"), D0)


@pytest.fixture(scope="module")
def signals():
    return replay.synthetic(H)[0]


@pytest.mark.parametrize("channel", replay.CHANNELS)
def test_held_physics_and_derivatives(engine, signals, channel):
    rows = signals[channel]
    ref = engine(H, channel, rows)
    # Independently recover accelerations from consecutive velocities/rates.
    np.testing.assert_allclose(np.diff(rows[:, 2:5], axis=0) / 0.01, ref[:-1, :3], atol=1e-6, rtol=0)
    jac = s.jacobian(H, channel, rows, ref[:, :3])
    for i, key in enumerate(s.SINGLES[channel]):
        eps = 1e-5
        plus, minus = (engine(s.vary(H, key, e), channel, rows) for e in [eps, -eps])
        np.testing.assert_allclose(
            (plus - minus)[:, :3] / (2 * eps), jac[:, :, i], rtol=1e-7, atol=1e-9
        )
    assert s.spectrum(jac[:1900])["rank"] == (1 if channel == "position" else 0)
    assert s.spectrum(jac[1999:])["rank"] == (1 if channel == "position" else 8)
    joint = "mass_and_D_T" if channel == "position" else "J_and_torque"
    for e in (-0.2, 0.2):
        np.testing.assert_allclose(engine(s.vary(H, joint, e), channel, rows), ref, atol=1e-12, rtol=0)


@pytest.mark.parametrize(
    "key,ratio",
    [("D_T", 1.05), ("mass_kg", 1 / 1.05), ("hover_h", 1 / 1.05), ("opposed_mass_D_T", 1.05 / 0.95)],
)
def test_signed_hover(engine, signals, key, ratio):
    rows = signals["position"][:1900]
    delta = engine(s.vary(H, key, 0.05), "position", rows) - engine(H, "position", rows)
    assert delta[-1, 2] == pytest.approx(-G * (ratio - 1), abs=1e-7)
    assert delta[-1, 8] == pytest.approx(G * (ratio - 1), abs=1e-7)
    assert np.max(abs(delta[:, [0, 1, 3, 4, 6, 7]])) == 0


def test_product_and_triangle(engine, signals):
    h, _ = simulation()
    v = s.vary(h, "Jxz", 0.05)[replay.JKEY]
    assert v[2] == v[6] == pytest.approx(0.05 * np.sqrt(0.0239 * 0.044))
    assert h[replay.JKEY][2] == 0
    with pytest.raises(ValueError, match="三角"):
        s.vary(h, "Jzz", 0.1)
    rows = signals["attitude"]
    delta = engine(s.vary(H, "diagonal_only", 0), "attitude", rows) - engine(H, "attitude", rows)
    assert not delta[:1900].any()
    assert np.max(abs(delta[2000:, 6:])) > 0


@pytest.mark.parametrize("column,value", [(0, 10000), (1, 2), (3, np.nan), (5, 0), (9, 0.1), (11, 0.4)])
def test_invalid_rows(engine, signals, column, value):
    rows = signals["position"][:10].copy()
    rows[1, column] = value
    with pytest.raises(ValueError):
        engine(H, "position", rows)


def test_budget_and_grid():
    b = s.budget(0.1)
    for k in ("low", "high"):
        assert abs(G * b["D_T_" + k]) == pytest.approx(0.1)
        assert abs(G / (1 + b["mass_or_h_" + k]) - G) == pytest.approx(0.1)
    with pytest.raises(ValueError):
        s.budget(G)
    items = [
        dict(
            dataset="x500",
            window="excitation",
            channel="position",
            case="D_T",
            step=e,
            disturbance_rms=abs(e) * G,
        )
        for e in s.STEPS
    ]
    assert (
        next(r for r in s.grid_limits(items) if r["case"] == "D_T" and r["example_rms_budget"] == 0.1)[
            "largest_tested_passing_pair"
        ]
        == 0.01
    )
    assert not s.ranking([r for r in items if r["step"] > 0])


def test_voltage_and_offset():
    a, b = s.voltage(Q, 0)
    assert a["hover"] == pytest.approx(0.5)
    # Independent quadratic root, including idle, before board linearization.
    x = (-0.6 + np.sqrt(0.36 + 1.6 * 0.4 * (16 / 14) ** 2)) / 0.8
    assert b["hover"] == pytest.approx(x)
    assert b["equilibrium_stale_D_T_bias_down_m_s2"] == pytest.approx(G * (2 * x - 1))
    assert b["fixed_h0_force_minus_weight_N"] == pytest.approx((1.6 * G - 0.8) * ((14 / 16) ** 2 - 1))
    assert s.voltage(Q, 0.4)[1]["hover"] == pytest.approx(0.4 * (16 / 14) ** 2)
    offset = next(s.offset(H))
    assert offset["moment_Nm"] == pytest.approx(1.7 * G * 0.001)
    assert offset["pitch_rad_s2"] < 0 < offset["roll_rad_s2"]


def test_d1_ledger_against_true_d0(engine, tmp_path):
    h, mark = simulation()
    trace.trace(tmp_path, h, mark)
    data, windows, expected, alt = replay.history(tmp_path, D0)
    assert windows["excitation"] == (54964000, 76964000)
    assert sum(map(len, data.values())) == 31047
    for ch, rows in data.items():
        np.testing.assert_allclose(engine(h, ch, rows), expected[ch], rtol=0, atol=1e-10)
    rows = data["attitude"]
    assert np.array_equal(rows[:, :9], alt[:, :9])
    changed = (rows[:, 9:] != alt[:, 9:]).any(axis=1)
    assert changed.sum() == 70
    delta = engine(h, "attitude", alt) - engine(h, "attitude", rows)
    assert not delta[~changed, :3].any()
    assert np.max(abs(delta[:, 6:])) > 0
    corrupt = tmp_path / "corrupt"
    corrupt.mkdir()
    (corrupt / "pairs.csv").write_bytes(b"modified test copy")
    with pytest.raises(ValueError, match="原始记录"):
        replay.history(corrupt, D0)
