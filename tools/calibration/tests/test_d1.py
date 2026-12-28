"""No live middleware. Integration tests use private D0 namespaces and immutable inputs."""

import copy
import subprocess
from pathlib import Path

import numpy as np
import pytest
import yaml

from tools.calibration import allocation as ca
from tools.calibration import excel, inertia, logs, power, profile, streams
from tools.calibration.__main__ import simulation
from tools.calibration.common import BOOK, D0, ROOT, SEAL, G, load, save, sha, write

FIX = Path(__file__).resolve().parents[1] / "fixtures"
QUAD = load(FIX / "quad.json")
HARD = load(FIX / "test_only.json")


def test_biff8_blank(tmp_path):
    original = sha(BOOK)
    rows, report = excel.read_book(BOOK, tmp_path)
    assert original == sha(BOOK)
    assert report["groups"] == dict(A=44, B=38, P=12, C=18)
    assert not report["errors"]
    if original == "366341e97c3a52d0cd3f9f14a63c1a18ec7f5079cdf71d083e3be9cec516cd75":
        assert not rows and report["missing"] == 346


def test_field_order_zero_duplicate_and_cell_error(monkeypatch, tmp_path):
    # Simulate a changed sheet in memory. No workbook writer.
    real = excel.xlrd.open_workbook(file_contents=BOOK.read_bytes()).sheet_by_name("实机标定")
    data = [real.row_values(i) for i in range(real.nrows)]
    types = [list(real.row_types(i)) for i in range(real.nrows)]
    for k, v, typ in [("A04", 0.0, 2), ("A01", 1800.0, 2), ("A08", 22, 5)]:
        i = next(i for i, row in enumerate(data) if row[1] == k)
        data[i][3], types[i][3] = v, typ
    for rows in (data, types):
        rows[9], rows[12] = rows[12], rows[9]
        rows.append(rows[10])

    class Book:
        nrows = len(data)
        biff_version = 80

        def sheet_by_name(self, name):
            return self

        def row_values(self, i):
            return data[i]

        def row_types(self, i):
            return types[i]

    monkeypatch.setattr(excel.xlrd, "open_workbook", lambda **kw: Book())
    rows, report = excel.read_book(BOOK, tmp_path)
    assert rows["A04"]["value"] == 0 and rows["A01"]["value"] == 1.8
    assert "A02" not in rows and "A08" not in rows and len(report["errors"]) >= 3


@pytest.mark.parametrize(
    "dim,x,u,expected",
    [
        ("N", 1000, "gf", G),
        ("m", 15, "in", 0.381),
        ("kg·m²", 1e7, "g·mm²", 0.01),
        ("rad/s", 60, "rpm", 2 * np.pi),
        ("s", 54, "ms", 0.054),
        ("rad", 90, "°", np.pi / 2),
        ("kg", 0, "g", 0),
    ],
)
def test_units(dim, x, u, expected):
    assert excel.convert("dummy", "value", x, dim, u, ROOT)[0] == pytest.approx(expected)


@pytest.mark.parametrize(
    "k,f,x,d,u",
    [
        ("A01", "value", 0, "kg", "kg"),
        ("A01", "value", -2, "kg", "g"),
        ("A01", "value", 2, "kg", "mm"),
        ("A01", "value", "2", "kg", "g"),
        ("A19a", "x", -2, "m", "mm"),
        ("A18d", "motor", "M5", "motor", "-"),
        ("A18a", "spin", "unknown", "spin", "-"),
        ("B16a", "value", "missing.ulg", "附件名", "附件名"),
    ],
)
def test_reject(k, f, x, d, u):
    with pytest.raises(ValueError):
        excel.convert(k, f, x, d, u, ROOT)


def test_wiring():
    a = {"A18" + c: dict(motor=i + 1, rotor=i, spin="CW") for i, c in enumerate("abcd")}
    assert excel.conflicts(a)
    a["A18a"].update(motor=2, spin="CCW")
    assert len(excel.conflicts(a)) >= 3


@pytest.mark.parametrize(
    "j", [np.diag([0, 1, 1]), np.diag([1, 1, 3]), [[1, 1, 0], [0, 1, 0], [0, 0, 1]]]
)
def test_bad_tensor(j):
    with pytest.raises(ValueError):
        inertia.assess(j)
    assert inertia.workbook_tensor({"B01": {"value": 1}}) is None


def test_inertia_by_quadrature():
    # Gauss points integrate x² exactly on a uniform cuboid.
    parts = copy.deepcopy(QUAD["parts"])
    parts[1]["mass"] = 0.6
    parts[2]["position"][2] = 0.08
    numeric = np.zeros((3, 3))
    nodes = []
    for p in parts:
        for a in np.ndindex(2, 2, 2):
            r = np.array(p["position"]) + (np.array(a) - 0.5) * p["dimensions"] / np.sqrt(3)
            nodes.append((r, p["mass"] / 8))
    cg = sum(x * w for x, w in nodes) / sum(w for x, w in nodes)
    for x, m in nodes:
        a, b, c = x - cg
        cross = np.array([[0, -c, b], [c, 0, -a], [-b, a, 0]])
        numeric += m * cross.T @ cross
    r = inertia.components(parts, 1.6)
    np.testing.assert_allclose(r["centroid_from_reference_m"], cg, atol=1e-14)
    np.testing.assert_allclose(r["inertia_cg_frd_kg_m2"], numeric.ravel(), atol=1e-14)
    assert r["mass_delta_kg"] == pytest.approx(0.2) and r["diagonal_relative_error"] > 0
    assert np.shape(r["uniform_95_interval"]) == (2, 13)


def test_cad_and_shapes():
    r = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    cad = dict(
        to_frd=r,
        convention="products",
        matrix=[[2, 0.3, 0], [0.3, 4, 0], [0, 0, 5]],
        about="origin",
        mass_kg=1,
        cg_from_origin_m=[1, 0, 0],
    )
    np.testing.assert_allclose(
        inertia.cad(cad)["inertia_cg_frd_kg_m2"], [3, 0.3, 0, 0.3, 2, 0, 0, 0, 4]
    )
    for shape, expected in [
        ("plate", [0.75, 1 / 3, 13 / 12]),
        ("cylinder", [1.75, 1.75, 2]),
        ("point", [0, 0, 0]),
    ]:
        j = inertia.intrinsic(dict(mass=1, dimensions=[2, 3], shape=shape, to_frd=np.eye(3)))
        np.testing.assert_allclose(j, np.diag(expected))


def test_inverse_and_missing_yaw():
    x = np.linspace(0, 1, 25)
    for a in (0, 0.43, 1):
        np.testing.assert_allclose(power.inverse(power.relative(x, a), a), x)
    pts = copy.deepcopy(QUAD["points"][:9])
    for p in pts:
        p["power"] = p.pop("reaction") * p["omega"]
    model = power.fit(pts, QUAD["curve"])
    assert model["factor"] == pytest.approx(0.4)
    assert power.at(model, 0.5, 0.4)[2] is None
    assert power.symmetric(1, 0.5, 0.4, 12, None)["torque_nm_per_unit"][2] is None
    shaft = power.fit(pts, dict(**QUAD["curve"], power_type="shaft"))
    _, df, dq = power.at(shaft, 0.5, 0.4)
    assert dq == pytest.approx(0.018 * df)
    with pytest.raises(ValueError):
        power.fit(pts[1:], QUAD["curve"])


def test_weak_and_saturation():
    pos = [m["pos"] for m in QUAD["motors"]]
    e, weak = ca.effectiveness(pos, [[0, 0, -1]] * 4, [1] * 4, [0.05, 0.05, -0.05, -0.05])
    assert weak[2] and np.linalg.matrix_rank(e) == 3
    e, weak = ca.effectiveness(pos, [[0, 0, -1]] * 4, [0.01] * 4, [0.2] * 4)
    assert weak.all()
    assert ca.allocate(np.ones((4, 6)), [1, 0, 1, 0, 0, 0])["saturated"]


def test_px4_analytical_and_numerical(tmp_path):
    a = ca.audit(SEAL, tmp_path)
    assert a["rank"] == 4 and a["svd_max_delta"] < 1e-5 and not any(a["ports"])
    model = power.fit(QUAD["points"][:9], QUAD["curve"])
    mass, h = QUAD["mass_kg"], 0.5
    motors = QUAD["motors"]
    diff = power.differential(mass, h, motors, a["mix"], [model] * 4, 0)
    slope = (mass * G / 4 - 0.2) / 0.4
    analytic = power.symmetric(mass, h, 0.48, slope, slope * 0.018)
    np.testing.assert_allclose(diff["torque_nm_per_unit"], analytic["torque_nm_per_unit"], rtol=2e-6)
    assert diff["thrust_n_per_unit"] == pytest.approx(mass * G / h)

    def physical(cmd):
        u = a["mix"][:, [0, 1, 2, 5]] @ (cmd * [1, 1, 1, -1])
        f = 0.2 + slope * (0.6 * u + 0.4 * u * u)
        return (
            np.array(
                [
                    [-m["pos"][1], m["pos"][0], 0.018 if m["spin"] == "CCW" else -0.018, 1]
                    for m in motors
                ]
            ).T
            @ f
        )

    p = np.array([0, 0, 0, h])
    jac = np.array([(physical(p + d) - physical(p - d)) / 2e-5 for d in np.eye(4) * 1e-5]).T
    np.testing.assert_allclose(diff["jacobian"], jac, atol=2e-8)
    altered = copy.deepcopy(motors)
    altered[0]["pos"][1] += 0.09
    assert power.differential(mass, h, altered, a["mix"], [model] * 4, 0)["warnings"]
    no_q = dict(model, q_coeff_Nm=None)
    assert power.differential(mass, h, motors, a["mix"], [no_q] * 4, 0)["torque_nm_per_unit"][2] is None


@pytest.fixture(scope="session")
def oracle(tmp_path_factory):
    path = tmp_path_factory.mktemp("d0") / "oracle"
    subprocess.run(["bash", profile.HERE / "bridge/build.sh", D0, path], check=True)
    return path / "build/probe"


def test_cpp_readback_and_tamper(tmp_path, oracle):
    h = dict(HARD, parameter_set_sha256=profile.digest(HARD))
    assert (
        h["parameter_set_sha256"] == "47dc5cc52777d20ef7cba6ff1ccc5f23427c8a1e3d63a47ba3b7a2dc21f97e0c"
    )
    doc = yaml.safe_load((D0 / "config/px4_v118_shadow.yaml").read_text())
    doc["pregme_control"]["ros__parameters"]["hardware"] = h
    path = tmp_path / "synthetic_only.yaml"
    write(path, yaml.safe_dump(doc))
    read = profile.verify(path, tmp_path, synthetic=True, exe=oracle)
    assert read["known_input_max_error"] < 1e-10 and read["mass"] == h["mass_kg"]
    for name in ("production_reject", "tampered"):
        work = tmp_path / name
        work.mkdir()
        if name == "tampered":
            h["mass_kg"] += 0.01
            path = work / "bad.yaml"
            write(path, yaml.safe_dump(doc))
        with pytest.raises(subprocess.CalledProcessError):
            profile.verify(path, work, synthetic=name == "tampered", exe=oracle)


def test_incomplete_and_packet_guard(tmp_path, oracle):
    result = profile.emit(tmp_path, "INCOMPLETE", exe=oracle)
    assert not result["calibrated"] and result["digest"] == "unset"
    packet = tmp_path / "bad.json"
    save(packet, dict(kind="synthetic_test_only", hardware=HARD, sources={}))
    for s in ["SHADOW_READY", "VALIDATED"]:
        with pytest.raises(ValueError):
            profile.emit(tmp_path, s, packet, exe=oracle)
    assert not (tmp_path / "candidate.yaml").exists()


def test_mismatch_and_missing(tmp_path):
    ev = [
        (streams.T, 100, 100, 100, dict(xyz=[0, 0, 0])),
        (streams.W, 60101, 60101, 60101, dict(xyz=[0, 0, 0])),
        (streams.W, 80000, 79000, 81000, dict(xyz=[0, 0, 0])),
        (
            streams.A,
            85000,
            85000,
            85000,
            dict(
                unallocated_torque=[0] * 3,
                unallocated_thrust=[0] * 3,
                actuator_saturation=[0] * 4 + [2] * 12,
            ),
        ),
    ]
    result = logs.analyze(ev, HARD, tmp_path)
    assert not result["pairs"] and result["issues"]["时间错配或超龄"] == 1
    assert not result["saturation_frames"] and result["hover_h"] is None


def test_simulation_history():
    h, mark = simulation()
    metric = load(ROOT / "docs/evidence/t10/metrics.json")
    assert metric["profile"] == mark
    assert metric["dds"][streams.F]["bag_n"] == 13600
    np.testing.assert_allclose(
        profile.position(h, [1, 0, 0, 0], [0, 0, -h["mass_kg"] * G / h["thrust_n_per_unit"]]),
        0,
        atol=1e-12,
    )


def test_dummy_log_held_input_and_sync(tmp_path):
    t = 100000000

    def s(t):
        return (
            streams.S,
            t,
            t,
            t,
            dict(
                source_protocol=2,
                remote_timestamp=t,
                estimated_offset=-4000,
                observed_offset=-4000,
                round_trip_time=2000,
            ),
        )

    events = [s(t), s(t + 100000)]
    for i in range(3):
        n = t + 110000 + i * 10000
        for topic, payload in [
            (streams.Q, dict(q=[1.0, 0, 0, 0])),
            (streams.F, dict(xyz=[0, 0, -0.49])),
            (streams.T, dict(xyz=[0, 0.01 * i, 0])),
            (streams.W, dict(xyz=[0, 0, 0])),
            (streams.V, dict(vx=0, vy=0, vz=0, v_xy_valid=True, v_z_valid=True)),
        ]:
            events.append((topic, n, n, n, payload))
    r = logs.analyze(events, HARD, tmp_path, require_sync=True)
    assert r["pairs"] == 6
    import csv

    with (tmp_path / "pairs.csv").open(encoding="utf-8-sig") as f:
        rows = [row for row in csv.DictReader(f) if row["channel"] == "attitude"]
    assert float(rows[1]["known_y"]) > 0 and float(rows[1]["innovation_y"]) == 0
    assert float(rows[2]["innovation_y"]) < 0
    assert not logs.sync_ok(
        dict(
            source_protocol=2,
            remote_timestamp=t,
            estimated_offset=-4000,
            observed_offset=-4000,
            round_trip_time=10000,
        ),
        t,
        t,
        None,
    )


def test_signal_and_reaction_evidence():
    pts = copy.deepcopy(QUAD["points"][:9])
    for p in pts:
        p.pop("reaction")
    with pytest.raises(ValueError):
        power.fit(pts, dict(**QUAD["curve"], reaction_ratio_m=0.01))
    for p in pts:
        x = (p["drive"] - 1100) / 800
        p["drive"] = 0.75 * x + 0.25 * x * x
    cfg = dict(kind="official", source="synthetic unit test", domain="allocator", recorded_factor=0.25)
    assert power.fit(pts, cfg)["factor"] == pytest.approx(0.4)
