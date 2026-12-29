"""Real-time generated CDR. 'off' and 'on' use the same generator in separate processes."""
import hashlib
import json
import resource
import sys
import time
from collections import Counter
from pathlib import Path

from rclpy.serialization import serialize_message
from tools.flight_recorder import Recorder, load_config
from tools.flight_recorder.topics import TOPICS, definitions
from synthetic import HZ, DURATION, companions, messages
from verify import reread


def run(mode, out, seconds, factor):
    assert seconds > 0 and 1 <= factor <= 10
    definitions()
    cfg = load_config()
    cfg.update(root=str(out/"合成飞行"), aircraft_id="synthetic-v6x", source="synthetic",
               min_free_bytes=64 << 20, split_bytes=2 << 20 if mode == "sample" else 32 << 20)
    recorder = None
    if mode != "off":
        recorder = Recorder(cfg)
        recorder.start()
    publishers = {n: [{"type": k, "node": "/pregme_control" if n.startswith("/eso/") else "/synthetic"}]
                  for n, k in TOPICS.items()}
    counts = Counter()
    expected = {t: hashlib.sha256() for t in TOPICS}
    overrun_ms = 0.
    dropped = 0
    start, cpu, base = time.monotonic_ns(), time.process_time(), time.time_ns()//1000
    try:
        for i in range(seconds*HZ*factor):
            due = start+i*5_000_000//factor
            delay = due-time.monotonic_ns()
            if delay > 0:
                time.sleep(delay/1e9)
            overrun_ms = max(overrun_ms, (time.monotonic_ns()-due)/1e6)
            if recorder and i % (HZ//4) == 0:
                recorder.graph(nodes=["/pregme_control", "/synthetic"], publishers=publishers)
            for name, m in messages(i, base+i*5000//factor, base):
                payload = serialize_message(m)
                counts[name] += 1
                expected[name].update(payload)
                if recorder and not recorder.submit(name, payload):
                    dropped += 1
    finally:
        elapsed = (time.monotonic_ns()-start)/1e9
        cpu_s = time.process_time()-cpu
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        if recorder:
            recorder.close()
    n = sum(counts.values())
    result = dict(mode=mode, seconds=elapsed, generated=n, hz=n/elapsed,
                  process_cpu_s=cpu_s, cpu_one_core_pct=100*cpu_s/elapsed,
                  peak_rss_kib=rss, generator_max_late_ms=overrun_ms, refused=dropped,
                  capture_factor=factor, close_s=(time.monotonic_ns()-start)/1e9-elapsed)
    if recorder:
        session = recorder.path
        (out/"session.txt").write_text(str(session)+"\n")
        assert not recorder.error, recorder.error
        size = sum(p.stat().st_size for p in session.rglob("*") if p.is_file())
        result.update(total_bytes=size, bytes_per_second=size/elapsed)
        data = reread(session)
        (out/"reread.json").write_text(json.dumps(data, indent=2)+"\n")
        result.update(db_files=data["db_files"], parsed=sum(data["counts"].values()))
        assert not dropped and counts == data["counts"], counts-data["counts"]
        assert data["sha256"] == {t: d.hexdigest() for t, d in expected.items()}
        if mode == "sample":
            assert seconds == DURATION and data["db_files"] > 1
            assert data["edges"] == [1, 2, 1, 2, 1, 2, 1] and 34 in data["faults"]
            companions(out, base)
    print(json.dumps(result, indent=2))
    (out/(mode+".json")).write_text(json.dumps(result, indent=2)+"\n")


if __name__ == "__main__":
    run(sys.argv[1], Path(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4]))
