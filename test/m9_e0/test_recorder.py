"""Host-only tests. No DDS context, serial device or service manager."""

import csv
import json
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import sys
import threading
from types import SimpleNamespace

import pytest
from rclpy.serialization import serialize_message, deserialize_message
from tools.flight_recorder import Recorder, load_config, archive, ros
from tools.flight_recorder.topics import CORE, TOPICS, EVENT, STATUS, classes
from tools.flight_recorder.quality import Clock, Monitor
from tools.flight_recorder.__main__ import status


@pytest.fixture()
def cfg(tmp_path):
    return dict(
        load_config(),
        root=str(tmp_path / "中文 实验"),
        aircraft_id="一号机",
        source="synthetic",
        min_free_bytes=1048576,
    )


def frames(rec, skip=()):
    for n, cls in classes().items():
        if n not in skip:
            assert rec.submit(n, serialize_message(cls(timestamp=10)))


def hashes(root):
    return {p: archive.sha(p) for p in root.rglob("*") if p.is_file()}


@pytest.mark.parametrize(
    "patch",
    [
        dict(mode=1),
        dict(mode=2),
        dict(mode=3),
        dict(enable_control_output=True),
        dict(aircraft_id="../archive"),
        dict(queue_size=0),
        dict(root="relative"),
        dict(topics={}),
    ],
)
def test_refuse_config(cfg, patch):
    with pytest.raises(ValueError):
        Recorder({**cfg, **patch})


def test_environment(cfg, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "93")
    monkeypatch.delenv("PARENT_NET", raising=False)
    with pytest.raises(ValueError):
        ros.preflight(cfg)
    with pytest.raises(ValueError):
        ros.preflight(dict(cfg, source="board", min_free_bytes=1 << 30))
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "0")
    with pytest.raises(ValueError):
        ros.preflight(cfg)


def test_independent_and_unique(cfg, monkeypatch):
    r = Recorder(cfg).start()
    try:
        with pytest.raises(BlockingIOError):
            Recorder(cfg).start()
        with pytest.raises(BlockingIOError):
            with archive.quiescent(r.path):
                pass
        with pytest.raises(ValueError):
            r.submit("/unexpected", b"")
        frames(r, skip={EVENT})  # Event-triggered channel can be silent.
        r.graph(["/pregme_control"], {EVENT: [dict(node="/pregme_control", type=TOPICS[EVENT])]})
    finally:
        r.close()
    before = hashes(r.path)
    assert archive.verify(r.path)["event_publisher_seen"]
    assert not r.submit(STATUS, b"")
    monkeypatch.setattr("time.time_ns", lambda: r.start_wall - 10_000_000_000)
    s = Recorder(cfg).start()
    frames(s)
    m = s.close()
    assert s.path != r.path and m["state"] == "COMPLETE" and hashes(r.path) == before
    assert Path(load_config(s.root / ".latest.json")["path"]) == s.path


def test_low_disk_start_and_runtime(cfg, monkeypatch):
    with pytest.raises(OSError):
        Recorder(dict(cfg, min_free_bytes=2**62)).start()
    assert not Path(cfg["root"]).exists()
    r = Recorder(cfg).start()
    try:
        frames(r)
        monkeypatch.setattr(
            "shutil.disk_usage", lambda p: SimpleNamespace(free=cfg["min_free_bytes"])
        )
        assert r.halt.wait(5)
    finally:
        m = r.close()
    assert m["state"] == "INCOMPLETE" and m["reason"] == "low_disk"
    assert m["written"] == len(TOPICS)
    with pytest.raises(ValueError):
        archive.verify(r.path)


def test_slow_storage_and_queue(cfg, monkeypatch):
    gate = threading.Event()
    busy = threading.Event()
    func = Recorder._receive

    def stall(self, *args):
        busy.set()
        gate.wait(5)
        return func(self, *args)

    monkeypatch.setattr(Recorder, "_receive", stall)
    r = Recorder(dict(cfg, queue_size=2)).start()
    try:
        data = serialize_message(classes()[STATUS]())
        assert r.submit(STATUS, data) and busy.wait(2)
        assert [r.submit(STATUS, data) for _ in range(4)] == [True, True, False, False]
    finally:
        gate.set()
        m = r.close()
    assert m["queue_peak"] == 2 and m["overflow"] == 2 and m["written"] == 3
    assert m["drops"] == {STATUS: 2} and m["state"] == "INCOMPLETE"


def test_write_failure_is_local(cfg, monkeypatch):
    def fail(*args):
        raise OSError("injected storage failure")

    r = Recorder(cfg).start()
    with monkeypatch.context() as mp:
        mp.setattr(Recorder, "_receive", fail)
        r.graph([], {})
        assert r.halt.wait(5)
        with pytest.raises(OSError):
            r.close()
    assert load_config(r.path / "manifest.json")["state"] == "ERROR"
    s = Recorder(cfg).start()
    assert s.path != r.path
    frames(s)
    assert s.close()["state"] == "COMPLETE"


@pytest.mark.parametrize("failure", ["missing", "rmw", "checksum", "index", "wal", "empty"])
def test_integrity(cfg, failure):
    r = Recorder(cfg).start()
    if failure != "empty":
        frames(r, skip={CORE[4]} if failure == "missing" else set())
    if failure == "rmw":
        r.lost(STATUS, 3)
    m = r.close()
    if failure == "checksum":
        path = r.path / "metadata/config.json"
        path.write_bytes(path.read_bytes() + b"x")
    if failure == "index":
        p = r.path / archive.RECEIPTS
        p.write_text(p.read_text().replace("\n1,", "\n3,"))
        archive.seal(r.path, m)  # A consistent hash alone cannot hide a row mismatch.
    if failure == "wal":
        Path(str(archive.volumes(r.path)[0]) + "-wal").write_bytes(b"incomplete")
    with pytest.raises(ValueError):
        archive.verify(r.path)


def test_unsafe_observations_do_not_stop(cfg):
    r = Recorder(cfg).start()
    t = classes()
    # Graph observations only. Never construct a ROS publisher.
    r.graph(["/pregme_control"], {"/fmu/in/test": [dict(node="/unexpected")]})
    r.graph([], {})
    unsafe = t[STATUS](
        active_mode=3,
        requested_mode=1,
        output_enabled=True,
        offboard_preparing=True,
        torque_setpoint_frd=[0.1, 0.0, 0.0],
        fault_flags=34,
    )
    r.submit(STATUS, serialize_message(unsafe))
    for n in (1, 4):
        r.submit(EVENT, serialize_message(t[EVENT](event_sequence=n)))
    for a in [1, 2, 1, 2, 1]:
        r.submit(CORE[3], serialize_message(t[CORE[3]](arming_state=a, failsafe=True)))
    frames(r)
    m = r.close()
    assert m["alarms"] == 2 and m["latest"]["unexpected_writers"] == []
    assert (
        m["topics"][CORE[3]]["count"] == 6
        and m["topics"][EVENT]["errors"]["event_discontinuity"] == 2
    )
    changes = [json.loads(x) for x in (r.path / "events/events.jsonl").read_text().splitlines()]
    assert [x["detail"]["fault_flags"] for x in changes if x["kind"] == "eso"] == [34, 0]
    assert {"mode_violation", "unexpected_writer", "position_valid", "allocator"} <= {
        x["kind"] for x in changes
    }
    assert (
        archive.verify(r.path)["state"] == "COMPLETE"
    )  # Archival check independent of safety verdict.


def test_bad_time_and_nan_retained(cfg):
    r = Recorder(cfg).start()
    n = CORE[0]
    cls = classes()[n]
    stamps = [2_000_000, 2_000_000, 1_900_000, 2_600_000, 0, 30_000]
    for i, ts in enumerate(stamps):
        msg = cls(timestamp=ts, timestamp_sample=ts, x=float("nan"))
        r.submit(
            n,
            serialize_message(msg),
            wall_ns=2_300_000_000 + i * 1000,
            mono_ns=1_000_000_000 + i * 10_000_000,
        )
    m = r.close()
    assert m["written"] == len(stamps)
    flags = m["topics"][n]["errors"]
    assert {"duplicate", "regression", "future", "old", "zero", "invalid_position"} <= flags.keys()
    with (r.path / archive.RECEIPTS).open() as f:
        assert [int(x["timestamp"]) for x in csv.DictReader(f)] == stamps
    with sqlite3.connect(archive.volumes(r.path)[0].as_uri() + "?immutable=1", uri=True) as db:
        values = [deserialize_message(row[3], cls).x for row in archive.rows(db)]
        assert all(x != x for x in values)


def sync(t):
    return SimpleNamespace(
        source_protocol=2,
        timestamp=t - 10,
        remote_timestamp=t - 100,
        estimated_offset=-1_000_000,
        observed_offset=-1_000_030,
        round_trip_time=9999,
    )


@pytest.mark.parametrize(
    "what", ["rtt", "step", "protocol", "regression", "timeout", "wall_jump", "residual", "reboot"]
)
def test_separate_clock_observer(what):
    c = Clock()
    for i in [1, 2]:
        t = 10_000_000 + i * 1_000_000
        assert not c.observe(t, t, sync(t))
        assert c.trusted == (i == 2)
    t += 1_000_000
    bad = sync(t)
    if what == "rtt":
        bad.round_trip_time = 10000
    if what == "step":
        bad.estimated_offset = bad.observed_offset = -1_005_001
    if what == "protocol":
        bad.source_protocol = 1
    if what == "residual":
        bad.observed_offset -= 5000
    if what == "regression":
        bad = sync(t - 1_100_000)
    if what == "reboot":
        bad.estimated_offset = bad.observed_offset = -t + 500
    if what == "timeout":
        assert c.observe(t + 2_000_000, t + 2_000_000)
        t += 2_000_000
    elif what == "wall_jump":
        assert c.observe(t + 5001, t)
    else:
        assert c.observe(t, t, bad)
    assert not c.trusted
    for i in [1, 2]:
        t += 1_000_000
        assert not c.observe(t, t, sync(t))
        assert c.trusted == (i == 2)


def test_disconnect_and_return():
    events = []
    mon = Monitor(lambda kind, *data: events.append(kind))
    msg = classes()[CORE[1]]()
    for t in [1, 2, 8]:
        mon.observe(CORE[1], msg, t * 10**9, t * 10**9)
    assert events.count("gap") == events.count("recovered") == 2
    assert "landed" not in mon.latest


def test_sigkill_and_salvage(cfg, tmp_path, capsys):
    config = tmp_path / "config.json"
    archive.atomic(config, cfg)
    child = """
from tools.flight_recorder import Recorder,load_config
from tools.flight_recorder.topics import classes,STATUS
from rclpy.serialization import serialize_message
import os,sys,time,signal
r=Recorder(load_config(sys.argv[1])).start()
data=serialize_message(classes()[STATUS](fault_flags=34))
for i in range(256):
    assert r.submit(STATUS,data)
while r.written<256 and not r.error:
    time.sleep(.01)
assert not r.error
os.kill(os.getpid(),signal.SIGKILL)
"""
    result = subprocess.run([sys.executable, "-B", "-c", child, str(config)], timeout=15)
    assert result.returncode == -signal.SIGKILL
    path = Path(load_config(Path(cfg["root"]) / ".latest.json")["path"])
    assert not (path / archive.SUMS).exists()
    status(path)
    assert "INCOMPLETE" in capsys.readouterr().out
    with pytest.raises(ValueError):
        archive.verify(path)
    before = hashes(path)
    recovered, n = archive.recover(path, 1)
    assert n == 256 and hashes(path) == before
    assert load_config(recovered / "manifest.json")["state"] == "INCOMPLETE"
    with pytest.raises(ValueError):
        archive.verify(recovered)
    with sqlite3.connect(archive.volumes(recovered)[0].as_uri() + "?immutable=1", uri=True) as db:
        assert [
            deserialize_message(row[3], classes()[STATUS]).fault_flags for row in archive.rows(db)
        ] == [34] * 256
    new = Recorder(cfg).start()
    assert new.path != path
    frames(new)
    new.close()
    assert hashes(path) == before


def test_salvage_after_broken_volume(cfg):
    r = Recorder(dict(cfg, split_bytes=100000)).start()
    msg = serialize_message(classes()[STATUS](timestamp=30))
    for _ in range(500):
        assert r.submit(STATUS, msg)
    r.close()
    dbs = archive.volumes(r.path)
    assert len(dbs) > 1
    dbs[-1].write_bytes(b"truncated")  # isolated temporary synthetic volume
    before = hashes(r.path)
    recovered, n = archive.recover(r.path, 1)
    assert 0 < n < 500 and hashes(r.path) == before
    assert load_config(recovered / "manifest.json")["errors"]


def test_no_event_and_no_writer_is_a_coverage_gap(cfg):
    r = Recorder(cfg).start()
    frames(r, skip={EVENT})
    r.graph(["/pregme_control"], {})
    m = r.close()
    assert m["missing_core"] == [EVENT] and m["state"] == "INCOMPLETE"
    with pytest.raises(ValueError):
        archive.verify(r.path)


def test_record_command_without_service_rejected(cfg, monkeypatch):
    monkeypatch.delenv("NOTIFY_SOCKET", raising=False)
    with pytest.raises(RuntimeError, match="systemd"):
        ros.record(dict(cfg, source="board"))
    assert not Path(cfg["root"]).exists()
