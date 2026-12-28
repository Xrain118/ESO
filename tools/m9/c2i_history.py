#!/usr/bin/env python3
"""Re-measure the C2-H anomalies from the immutable board records. No ROS or serial."""
import argparse
import hashlib
import json
import struct
from pathlib import Path


LIMIT_MS = (200, 200, 200, 750, 250, 200, 200, 200)


def records(path, meta, j):
    raw = (path / (meta["names"][j] + ".bin")).read_bytes()
    fmt = struct.Struct(meta["fmt"][j])
    if len(raw) != meta["counts"][j] * fmt.size:
        raise ValueError(f"Truncated channel {j} at {path}")
    return list(fmt.iter_unpack(raw))


def analyze(root):
    # Do not run any archived acquisition code, or use the previous CSV as input.
    hashes = {}
    for line in (root / "SHA256SUMS.txt").read_text().splitlines():
        digest, name = line.split(maxsplit=1)
        path = (root / name).resolve()
        if not path.is_relative_to(root.resolve()) or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError(f"Integrity failure for {name}")
        hashes[name] = digest
    totals = dict(eso=0, dds=0, graph=0, commands=0)
    anomalies = []
    overlaps = {}
    high_water = []
    for case in ("agent", "client", "flight", "trace", "board"):
        path = root / case
        m = json.loads((path / "meta.json").read_bytes())
        needed = ["meta.json", "extended.bin"] + [name + ".bin" for name in m["names"]]
        if m["error"] or not all(f"{case}/{file}" in hashes or f"./{case}/{file}" in hashes
                                 for file in needed):
            raise ValueError(f"Unverified {case} data")
        status = records(path, m, 8)
        ext = list(struct.iter_unpack(m["ext_fmt"], (path / "extended.bin").read_bytes()))
        if any(s[0] != x[0] or s[4] != x[1] or any(s[15:19]) or any(x[5:12])
               for s, x in zip(status, ext, strict=True)):
            raise ValueError("Unexpected Mode 0 status or unsafe control output")
        totals["eso"] += len(status)
        totals["graph"] += len(m["graph"])
        if any(num != 1 or pc[-1] != 1 or ctrl for t, num, pc, ctrl, end in m["graph"]):
            raise ValueError("Unexpected graph")
        double = [g for g in m["graph"] if max(g[2][:8]) > 1]
        if double:
            overlaps[case] = dict(queries=len(double),
                                  all_eight=sum(g[2][:8] == [2]*8 for g in double),
                                  span_ms=(double[-1][0] - double[0][0]) / 1e6)
        for j, limit in enumerate(LIMIT_MS):
            rows = records(path, m, j)
            totals["dds"] += len(rows)
            key = 5 if m["echo"][j].endswith("_sample") else 4
            if j == 3 and any(a[7] != 1 or a[8] or a[9] or a[11] == 14 for a in rows):
                raise ValueError("Unexpected vehicle state")
            high_water.append(dict(run=case, topic=m["names"][j], count=len(rows),
                                   duplicates=sum(a[key] == b[key] for a,b in zip(rows,rows[1:])),
                                   regressions=sum(a[key] > b[key] for a,b in zip(rows,rows[1:])),
                                   max_age_ms=max(v[1] - v[key]*1000 for v in rows)/1e6))
            for i, v in enumerate(rows):
                apparent = v[1] - v[key]*1000
                if 0 <= apparent <= limit * 1_000_000:
                    continue
                prev = rows[i-1] if i else None
                echoes = [s for s in status if s[7+j] == v[key]]
                anomalies.append(dict(run=case, topic=m["names"][j], index0=i,
                                      stamp_us=v[key], reader_age_ns=apparent,
                                      source_age_ns=v[2]-v[key]*1000, take_minus_rx_ns=v[1]-v[3],
                                      rx_minus_dds_write_ns=v[3]-v[2],
                                      step_us=v[key]-prev[key] if prev else None,
                                      gap_ns=v[0]-prev[0] if prev else None,
                                      previous_age_ns=prev[1]-prev[key]*1000 if prev else None,
                                      valid=bool(v[6]), payload=list(v[7:]), echoes=len(echoes),
                                      input_valid=sum(s[18] for s in echoes),
                                      faults=sorted({s[20] for s in echoes})))
    return dict(hashes_verified=len(hashes), totals=totals, overlaps=overlaps,
                anomalies=anomalies, channels=high_water)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("c2h", type=Path)
    p.add_argument("result", type=Path)
    args = p.parse_args()
    result = analyze(args.c2h)
    with args.result.open("x") as f:
        json.dump(result, f, allow_nan=False, indent=2)
        f.write("\n")
    print(json.dumps({k:v for k,v in result.items() if k != "channels"}, indent=2))
