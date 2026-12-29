"""Assertions independent of the recorder and analyzer."""
import csv
import hashlib
import json
import re
import sqlite3
import shutil
import tempfile
import sys
from collections import Counter
from pathlib import Path

from rclpy.serialization import deserialize_message
from tools.flight_recorder.topics import STATUS, TOPICS, classes


def reread(session):
    """Read every CDR, across all split files. Retain only small sets in memory."""
    types = classes()
    counts, checksums = Counter(), {t: hashlib.sha256() for t in TOPICS}
    states, faults = [], set()
    databases = sorted((session/"raw"/"rosbag").rglob("*.db3"),
                       key=lambda p: [int(x) for x in re.findall(r"\d+", p.stem)])
    assert databases, session
    start_end = {}
    for db in databases:
        con = sqlite3.connect(db.as_uri()+"?mode=ro&immutable=1", uri=True)
        assert con.execute("pragma integrity_check").fetchall() == [("ok",)]
        rows = con.execute("""select topics.name, topics.type, messages.data
                              from messages join topics on topics.id=messages.topic_id
                              order by messages.id""")
        for name, kind, payload in rows:
            assert TOPICS[name] == kind
            msg = deserialize_message(payload, types[name])
            counts[name] += 1
            checksums[name].update(payload)
            low, high = start_end.get(name, (msg.timestamp, msg.timestamp))
            start_end[name] = min(low, msg.timestamp), max(high, msg.timestamp)
            if kind.endswith("/VehicleStatus"):
                states.append((msg.timestamp, msg.arming_state))
            elif name == STATUS:
                faults.add(msg.fault_flags)
                assert not (msg.requested_mode or msg.active_mode or msg.output_enabled
                            or msg.offboard_preparing or any(msg.thrust_setpoint_frd)
                            or any(msg.torque_setpoint_frd))
        con.close()
    assert set(counts) == set(TOPICS), set(TOPICS)-set(counts)
    # Native reader must traverse every split as a single continuous bag as well.
    import rosbag2_py as bag
    # Humble SQLite READ_ONLY can still create empty WAL and SHM sidecars.
    with tempfile.TemporaryDirectory() as scratch:
        copy = shutil.copytree(session/"raw/rosbag", Path(scratch)/"rosbag")
        reader = bag.SequentialReader()
        reader.open(bag.StorageOptions(uri=str(copy), storage_id="sqlite3"),
                    bag.ConverterOptions("cdr", "cdr"))
        native = Counter()
        while reader.has_next():
            name, payload, _ = reader.read_next()
            native[name] += 1
        del reader
    assert native == counts, native-counts
    edges = []
    for _, state in sorted(states):
        if not edges or state != edges[-1]:
            edges.append(state)
    return dict(db_files=len(databases), counts=counts, edges=edges,
                ranges=start_end, faults=sorted(faults),
                sha256={t: h.hexdigest() for t, h in checksums.items()})


def report(out):
    summary = json.loads((out/"summary.json").read_text())
    quality = json.loads((out/"data_quality.json").read_text())
    assert summary["source"] == "synthetic" and quality["decoded"] == 29280
    assert quality["faults"]["34"] == 63 and not quality["mode_violations"]
    assert quality["state"] == "COMPLETE" and not quality["missing_core"]
    assert quality["alignment"]["matched"] == 32
    assert any(s["accepted"] and abs(s["agent"]["drift_ppm"]+15) < .1
               for s in quality["alignment"]["segments"])
    assert len(summary["hover"]) == 2 and min(h["start_s"] for h in summary["hover"]) >= 6.
    assert {s["phase"] for s in summary["phases"]} >= {"地面", "上锁", "解锁", "运动", "悬停",
                                                      "下降或降落", "起飞或爬升"}
    assert "notes" in quality and "params" in quality and not quality["ulog"]["corrupt"]
    for name in ("metrics.csv", "events.csv"):
        with (out/name).open(encoding="utf-8-sig") as f:
            assert len(list(csv.reader(f))) > 1
    html = (out/"index.html").read_text()
    assert "飞行" in html and "<script" in html
    assert len(list((out/"figures").glob("*.svg"))) == summary["plot_count"] >= 15
    for line in (out/"SHA256SUMS.txt").read_text().splitlines():
        checksum, name = line.split(maxsplit=1)
        path = (out / name.lstrip("*")).resolve()
        assert path.is_relative_to(out.resolve()) and hashlib.sha256(path.read_bytes()).hexdigest() == checksum
    print("Report files, metrics, events and hashes verified")


if __name__ == "__main__":
    report(Path(sys.argv[1]))
