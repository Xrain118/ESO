"""Recheck the local v1.18 contract and the actual sealed M0 observations, offline."""

import csv
from collections import Counter
import json
from pathlib import Path
import re
import sys
from types import SimpleNamespace
import yaml
import zipfile
import zlib

from tools.flight_recorder.archive import sha
from tools.flight_recorder.quality import Clock, Stream
from tools.flight_recorder.topics import TOPICS, CORE, definitions, classes, PX4

SEAL = "09a7f7b2ce50d52369df6dad51b90380ee0d1300a676e7cb1ed1e83016746e1d"
PX = Path.home() / "PX4-Autopilot-v1.18.0-hil"


def contract(out):
    relative = Path("src/modules/uxrce_dds_client")
    config = PX / relative / "dds_topics.yaml"
    pub = {r["topic"]: r for r in yaml.safe_load(config.read_text())["publications"]}
    generated = (PX / "build/cuav_fmu-v6x_default" / relative / "dds_topics.h").read_text()
    util = (
        (PX / relative / "utilities.hpp")
        .read_text()
        .split("static bool create_data_writer")[1]
        .split("return true;")[0]
    )
    assert "UXR_DURABILITY_TRANSIENT_LOCAL" in util and "UXR_RELIABILITY_BEST_EFFORT" in util
    sources = definitions()
    msgs = classes()
    with (out / "interfaces.csv").open("x") as f:
        writer = csv.writer(f)
        writer.writerow(
            ["name", "type", "core", "version", "msg_sha256", "rate_limit", "offered", "requested"]
        )
        for name, kind in TOPICS.items():
            msg = msgs[name]
            rate = None
            version = getattr(msg, "MESSAGE_VERSION", 0)
            if name.startswith("/fmu/"):
                key = re.sub("_v[0-9]+$", "", name)
                assert name == key + (f"_v{version}" if version else "")
                assert pub[key]["type"].replace("::", "/") == kind and f'"{key}"' in generated
                rate = pub[key].get("rate_limit")
                (path,) = (PX / "msg").rglob(msg.__name__ + ".msg")
                offered = "BEST_EFFORT/TRANSIENT_LOCAL"
            else:
                path = Path("src/eso_interfaces/msg") / (msg.__name__ + ".msg")
                offered = "RELIABLE/VOLATILE"
            assert path.read_bytes() == sources[kind]
            writer.writerow(
                [
                    name,
                    kind,
                    name in CORE,
                    version,
                    sha(path),
                    rate,
                    offered,
                    "BEST_EFFORT/VOLATILE",
                ]
            )
    print(f"{len(PX4)} PX4 + 2 ESO messages verified, DDS source {sha(config)}")


def history(out):
    archive = Path.home() / "px4-hil-artifacts/ESO-M9-C2-K-M0-SEAL-20261227-1206.zip"
    assert sha(archive) == SEAL
    with zipfile.ZipFile(archive) as f:
        d = json.loads(
            zlib.decompress(f.read(next(k for k in f.namelist() if k.endswith("/raw/long.z"))))
        )
    lo, hi = d["start"], d["goals"][0]
    streams = [Stream(k) for k in CORE[:8]]
    clock = Clock()
    faults, flags = Counter(), Counter()
    rtt, residual = [], []
    assert d["complete"] and hi - lo == 180_000_000_000
    assert d["names"] == [s.topic.split("/")[-1] for s in streams]
    # long.z is a summary, not a bag. Never synthesize missing fields or label it a flight.
    for i, t, w, p, *v in d["rows"]:
        if not lo <= t < hi and not (i == 8 and t < lo):
            continue
        if i == 8:
            sync = SimpleNamespace(
                timestamp=p,
                remote_timestamp=v[0],
                observed_offset=v[1],
                estimated_offset=v[2],
                round_trip_time=v[3],
                source_protocol=v[4],
            )
            decision = clock.observe(w, t // 1000, sync)
            if t >= lo:
                assert not decision and clock.trusted
                rtt.append(v[3])
                residual.append(abs(v[1] - v[2]))
        elif i < 8:
            assert not clock.observe(w, t // 1000) and clock.trusted
            msg = SimpleNamespace(timestamp=p, timestamp_sample=v[0])
            flags.update(streams[i].observe(w * 1000, t, msg, lambda *a: None, clock))
        elif i == 9:
            assert not any(v[:8])
            faults[v[8]] += 1
    graphs = [row for row in d["graph"] if lo <= row[0] < hi]
    assert len(graphs) == 719 and not any(g[2] for g in graphs)
    assert len(rtt) == 179 and max(rtt) == 6083 and max(residual) == 1536
    assert faults == {34: 9004} and sum(s.n for s in streams) == 90367 and not flags
    result = dict(
        original_sha256=SEAL,
        kind="historical_ground_summary",
        duration_s=180,
        rtt_max_us=max(rtt),
        residual_max_us=max(residual),
        dds=len(rtt),
        graph_checks=len(graphs),
        faults=faults,
        flags=flags,
        counts={s.topic: s.n for s in streams},
    )
    print(json.dumps(result))
    (out / "historical.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("assertions required")
    out = Path(sys.argv[1])
    out.mkdir(parents=True)
    contract(out)
    history(out)
