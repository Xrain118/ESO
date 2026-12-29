"""Offline-only regression tests. No ROS context, DDS or device access."""

import json
from xml.etree.ElementTree import fromstring
import numpy as np
import pytest
from tools.m9_e0 import data
from tools.m9_e0.__main__ import run
from tools.m9_e0.alignment import align, project
from tools.m9_e0.figures import thin
from tools.m9_e0.phases import classify, euler
from tools.m9_e0.review import analyse, spectrum
from tools.m9_e0.report import report


def clocks(n=10):
    t = np.arange(n)
    us = 1798500000000000 + t * 1000000
    boot = 10000000 + t * 1000015
    ros = dict(
        timestamp=us,
        remote_timestamp=us - 1500,
        source_protocol=np.full(n, 2),
        estimated_offset=boot - us,
        observed_offset=boot - us + 100,
        round_trip_time=np.full(n, 3000),
    )
    ul = {k: v.copy() for k, v in ros.items()}
    ul["timestamp"] = boot
    ros.update(mono_ns=(3000000 + t * 1000000) * 1000, wall_ns=(us + 3000) * 1000)
    return ros, ul


def test_alignment_with_drift_and_no_extrapolation():
    r, u = clocks()
    a = align(r, u)
    s = a["segments"][0]
    assert s["accepted"] and s["mono"]["drift_ppm"] == pytest.approx(-15, abs=0.001)
    assert s["mono"]["max_error_us"] < 0.001
    t = project(np.r_[5, u["timestamp"], 100000000], a, 3000000000)
    assert np.isnan(t[0]) and np.isnan(t[-1])
    np.testing.assert_allclose(t[1:-1], np.arange(10) - 0.003, atol=1e-8)


def test_clock_jump_splits_segments():
    r, u = clocks()
    r["mono_ns"][5:] += 100000000
    a = align(r, u)
    assert len(a["segments"]) == 2 and all(s["accepted"] for s in a["segments"])


def test_restart_cannot_join_two_boot_epochs():
    r, u = clocks()
    u["timestamp"][5:] -= 5000075
    for d in (r, u):
        for k in ("estimated_offset", "observed_offset"):
            d[k][5:] -= 5000075
    a = align(r, u)
    assert len(a["segments"]) == 2
    assert np.isnan(project(u["timestamp"], a, 0)).all()
    assert np.isnan(project(u["timestamp"][:5], a, 0)).all()


@pytest.mark.parametrize("problem", ["rtt", "source", "ambiguous", "few", "mismatch", "clock"])
def test_no_anchor_no_join(problem):
    r, u = clocks(3 if problem == "few" else 10)
    if problem == "rtt":
        for d in (r, u):
            d["round_trip_time"][:] = 10000
    if problem == "source":
        for d in (r, u):
            d["source_protocol"][:] = 1
    if problem == "ambiguous":
        u["remote_timestamp"] = np.repeat(u["remote_timestamp"][::2], 2)
    if problem == "mismatch":
        u["estimated_offset"] += 1
    if problem == "clock":
        r.pop("mono_ns")
    assert align(r, u)["status"] == "分域"


def hover():
    t = np.arange(30) * 0.1
    v = {k: np.zeros(len(t)) for k in "x y z vx vy vz".split()}
    for k in ("xy_valid", "z_valid", "v_xy_valid", "v_z_valid"):
        v[k] = np.ones(len(t), bool)
    return {
        data.U: dict(t=t, arming_state=np.full(30, 2)),
        data.L: dict(t=t, landed=np.zeros(30), ground_contact=np.zeros(30)),
        data.V: dict(t=t, **v),
        data.Q: dict(t=t, q=np.tile([1, 0, 0, 0], (30, 1))),
        data.F: dict(t=t, xyz=np.tile([0, 0, -0.5], (30, 1))),
        data.W: dict(t=t, xyz=np.zeros((30, 3))),
    }


def test_no_inferred_landing_in_outage():
    d = hover()
    spans, h = classify(d, 7)
    assert len(h) == 1 and h[0]["nominal_headroom"] == 0.5
    assert spans[-1]["phase"] == "未知" and not any("降落" in r["phase"] for r in spans)


@pytest.mark.parametrize(
    "problem", ["land_missing", "ground", "reset", "velocity", "nan", "attitude"]
)
def test_no_false_hover(problem):
    d = hover()
    if problem == "land_missing":
        d.pop(data.L)
    if problem == "ground":
        d[data.L]["landed"][:] = 1
    if problem == "reset":
        d[data.V]["xy_reset_counter"] = np.arange(30)
    if problem == "velocity":
        d[data.V]["v_z_valid"][:] = False
    if problem == "nan":
        d[data.V]["z"][:] = np.nan
    if problem == "attitude":
        d[data.Q]["q"][:] = 0
    assert classify(d, 3)[1] == []


def test_euler_and_spectrum():
    s = np.sqrt(0.5)
    np.testing.assert_allclose(euler(np.array([[s, 0, 0, s]])), [[0, 0, 90]], atol=1e-6)
    t = np.arange(800) / 200
    y = np.column_stack([np.sin(2 * np.pi * 36 * t)] * 3)
    f, v = spectrum(t, y)
    assert abs(f[v[:, 0].argmax()] - 36) < 0.3
    assert spectrum(t[:63], y[:63]) is None


def status():
    t = np.array([10**9, 1020000000, 1040000000])
    d = {k: np.zeros(3, dtype=int) for k in data.FIELDS[data.H].split()}
    for k in ("torque_setpoint_frd", "thrust_setpoint_frd"):
        d[k] = np.zeros((3, 3))
    d.update(fault_flags=np.array([34, 2, 0]), wall_ns=t, mono_ns=t, timestamp=t // 1000)
    return d


def graph():
    eps = {
        k: [dict(node="/pregme_control", type=data.topics.TOPICS[k])]
        for k in (data.topics.STATUS, data.topics.EVENT)
    }
    return dict(kind="graph", mono_ns=10**9, detail=dict(nodes=["/pregme_control"], publishers=eps))


@pytest.mark.parametrize(
    "problem",
    ["none", "no_graph", "no_nodes", "no_event_writer", "rogue", "bad_mode", "nonfinite", "output"],
)
def test_readonly_requires_graph_and_status(problem):
    d = status()
    g = graph()
    if problem == "no_nodes":
        g["detail"]["nodes"] = []
    if problem == "no_event_writer":
        g["detail"]["publishers"].pop(data.topics.EVENT)
    if problem == "rogue":
        g["detail"]["publishers"]["/fmu/in/unguarded"] = [dict(node="unexpected")]
    if problem == "bad_mode":
        d["requested_mode"][1] = 1
    if problem == "nonfinite":
        d["thrust_setpoint_frd"][1, 2] = np.nan
    if problem == "output":
        d["offboard_preparing"][1] = 1
    q = {"dual_clock": True, "problems": []}
    analyse(
        {data.H: d},
        {},
        dict(graph_checks=3, state="COMPLETE", written=3),
        [],
        [] if problem == "no_graph" else [g],
        q,
    )
    assert q["faults"] == {"34": 1, "2": 1, "0": 1}
    assert not q["safety_events"]
    if problem == "none":
        assert q["readonly"] == "抽查未见异常"
    elif problem.startswith("no_"):
        assert q["readonly"] == "证据不足"
    else:
        assert q["readonly"] == "发现告警"


def test_partial_report_no_anchors_and_escaped_operator_notes(tmp_path):
    q = dict(
        dual_clock=False,
        problems=[],
        ulog={"file": "?", "corrupt": False, "dropouts_ms": []},
        alignment=align({}, {}),
        notes={"file": "<b>", "sha256": "?", "preview": "</script><script>alert(1)</script>"},
    )
    u = {data.M: dict(timestamp=np.array([100, 120]), control=np.ones((2, 4)))}
    s, e, p = analyse({data.H: status()}, u, {}, [], [], q)
    assert not any("映射" in fig["title"] for fig in p)
    report(tmp_path, s, q, e, p)
    html = (tmp_path / "index.html").read_text()
    assert "<script>alert" not in html and "&lt;script&gt;" in html
    assert len(data.verify(tmp_path)) == len(p) + 5
    for f in (tmp_path / "figures").glob("*.svg"):
        fromstring(f.read_bytes())
    assert json.loads((tmp_path / "data_quality.json").read_text())["readonly"] == "证据不足"


def test_integrity_and_existing_destination(tmp_path):
    source = tmp_path / "中文"
    source.mkdir()
    raw = source / "重名"
    raw.write_text("before")
    (source / "SHA256SUMS.txt").write_text(data.digest(raw) + "  重名\n")
    assert data.verify(source)
    raw.write_text("after")
    with pytest.raises(ValueError, match="SHA-256"):
        data.verify(source)
    with pytest.raises(ValueError, match="已存在"):
        run(source, tmp_path)
    with pytest.raises(ValueError, match="原件"):
        run(source, source / "analysis")
    assert raw.read_text() == "after"


def test_preserve_peaks_and_breaks():
    y = np.ones((10000, 1))
    y[1234] = 27
    y[5678] = np.nan
    rows = thin(dict(y=y, t=np.arange(len(y))))
    assert None in rows and [1234, 27] in rows


def test_unrecovered_gap_has_no_landing():
    d = status()
    gap = dict(
        kind="gap",
        topic=data.topics.STATUS,
        mono_ns=1_500_000_000,
        detail=dict(last_ns=1_040_000_000),
    )
    q = dict(problems=[], dual_clock=True)
    summary, events, _ = analyse(
        {data.H: d}, {}, dict(written=3, state="COMPLETE", end_mono_ns=2_000_000_000), [], [gap], q
    )
    assert q["topics"][data.topics.STATUS]["open_gap"]
    assert (0.04, 1.0, "断流", "status（结束前未恢复）") in events
    assert not summary["phases"]
