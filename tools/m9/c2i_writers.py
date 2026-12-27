#!/usr/bin/env python3
"""Offline C2-I writer attribution. Times are board-local, never across boots.

Input: one directory per observation (meta.json, eight .bin, writers.gid,
agentsteps). An absent secondary capture or marker gives null, not zero.
A GID identifies the reported endpoint, not a live process. Times of callback,
DDS write and source sample are distinct. Age is apparent, not one-way delay.
"""
import argparse
from collections import Counter, defaultdict
import csv
import gzip
import json
from pathlib import Path
import struct

PACKET = struct.Struct("<4q3Q24sQ")
LIMIT_MS = (200, 200, 200, 750, 250, 200, 200, 200)
ZERO = "00" * 24


def ms(delta):
    return delta / 1_000_000


def ranges(graph, predicate):
    """Split at every negative graph observation. Single observations span 0."""
    intervals = []
    active = False
    for t, _, pubs, _, _ in graph:
        if predicate(pubs[:8]):
            if not active:
                intervals.append([t, t])
            intervals[-1][1] = t
            active = True
        else:
            active = False
    return intervals


def observed_count(values):
    return sum(values) if all(v is not None for v in values) else None


def order(values):
    return (len(values) - len(set(values)), sum(b < a for a, b in zip(values, values[1:])))


def load(path, meta):
    marks = {}
    if (path / "agentsteps").is_file():
        for line in (path / "agentsteps").read_text().splitlines():
            t, action, pid = json.loads(line)
            if action in marks or not meta["start"] <= t <= meta["last"]:
                raise ValueError(f"Invalid or repeated {action} at {path}")
            marks[action] = t
        times = [marks[k] for k in ("interrupt", "exited", "launch", "owner") if k in marks]
        if times != sorted(times):
            raise ValueError(f"Out-of-order markers at {path}")
    data = [[] for _ in LIMIT_MS]
    file = path / "writers.gid"
    if file.is_file():
        last = 0
        for t, wall, src, rx, stamp, sample, seq, gid, j in PACKET.iter_unpack(file.read_bytes()):
            if j >= len(data) or t < last:
                raise ValueError(f"Invalid writer record at {path}")
            last = t
            data[j].append((t, wall, src, rx, stamp, sample, seq, gid.hex()))
    count = path / "writers.count"
    if count.exists() and (not file.is_file() or int(count.read_text()) != sum(map(len, data))):
        raise ValueError(f"Writer count mismatch at {path}")
    return marks, data


def channel(path, meta, j, marks, rows, frames, ids):
    topic = meta["names"][j]
    tag = dict(run=path.name, topic=topic)
    if Path(topic).name != topic or not meta["fmt"][j].startswith("<6QB"):
        raise ValueError(f"Unexpected schema at {path}")
    raw = (path / (topic + ".bin")).read_bytes()
    primary = list(struct.iter_unpack(meta["fmt"][j], raw))
    if len(primary) != meta["counts"][j]:
        raise ValueError(f"Truncated {topic} at {path}")
    k = 5 if meta["echo"][j].endswith("_sample") else 4
    a, b = [r[k] for r in primary], [r[5] for r in rows]
    shared = Counter(a) & Counter(b)
    duplicate_a, back_a = order(a)
    duplicate_b, back_b = order(b)
    duplicate_pub, back_pub = order([r[4] for r in rows])
    ages = [r[1] - r[5]*1000 for r in rows]
    overlap = ranges(meta["graph"], lambda counts: counts[j] > 1)
    stop, exited, launch = (marks.get(x) for x in ("interrupt", "exited", "launch"))
    # Detailed graph queries are slower than count queries. A count alone
    # cannot identify which of two GIDs disappeared.
    details = [(t, end, {v[2].lower() for v in es[j][0]} - {ZERO})
               for t, es, end in meta["details"]]
    before = {g for t, end, gids in details if stop and end < stop for g in gids}
    pre_data = {r[7] for r in rows if stop and r[0] < stop} - {ZERO}
    old = next(iter(before)) if len(before) == 1 and before == pre_data else None
    listed = {g for t, end, gids in details for g in gids}
    by_gid = defaultdict(list)
    post, during = Counter(), Counter()
    for r, age in zip(rows, ages):
        t, wall, source, rx, stamp, sample, seq, gid = r
        by_gid[gid].append(r)
        after = t >= exited if exited is not None else None
        inside = any(start <= t <= end for start, end in overlap)
        if after:
            post[gid] += 1
        if inside:
            during[gid] += 1
        frames.writerow([path.name, topic, t, wall, source, rx, stamp, sample, seq, gid,
                         gid == old if old and gid != ZERO else None, after, inside, ms(age),
                         not 0 <= age <= LIMIT_MS[j]*1_000_000])
    for gid in sorted(listed | set(by_gid)):
        samples = by_gid.get(gid, [])
        times = [t for t, end, gids in details if gid in gids]
        absent = next((end for t, end, gids in details if times and t > times[-1]
                       and gid not in gids), None)
        sequence = [r[6] for r in samples]
        dup, back = order(sequence)
        kind = ("no_samples" if not sequence else "all_zero" if not any(sequence)
                else "single" if len(sequence) == 1 else "constant" if len(set(sequence)) == 1
                else "nonmonotonic" if dup or back else "increasing")
        ids.append(dict(**tag, gid=gid, matches_old=gid == old if old and gid != ZERO else None,
                        graph_first_ns=times[0] if times else None,
                        graph_last_ns=times[-1] if times else None, next_absent_end_ns=absent,
                        last_seen_from_exit_ms=ms(times[-1]-exited) if exited and times else None,
                        absent_by_from_exit_ms=ms(absent-exited) if exited and absent else None,
                        rows=len(samples), first_take_ns=samples[0][0] if samples else None,
                        last_take_ns=samples[-1][0] if samples else None,
                        after_exit=post[gid] if post else None,
                        in_overlap=during[gid] if during else None, sequence=kind,
                        sequence_repeats=dup if samples else None, sequence_back=back if samples else None))
    return dict(**tag, primary=len(a), secondary=len(b), matched=shared.total(),
                only_primary=len(a)-shared.total() if rows else None,
                only_secondary=len(b)-shared.total() if primary else None,
                primary_dup=duplicate_a, primary_back=back_a,
                secondary_dup=duplicate_b if b else None, secondary_back=back_b if b else None,
                publish_dup=duplicate_pub if b else None, publish_back=back_pub if b else None,
                limit_ms=LIMIT_MS[j], max_age_ms=ms(max(ages)) if ages else None,
                over_limit=sum(age > LIMIT_MS[j]*1_000_000 for age in ages) if ages else None,
                negative_age=sum(age < 0 for age in ages) if ages else None,
                distinct_gids=len(set(by_gid)-{ZERO}), unknown_gid=len(by_gid.get(ZERO, [])),
                unlisted_samples=sum(len(s) for g, s in by_gid.items() if g not in listed),
                old_gid=old, post_exit=post.total() if exited and rows else None,
                old_after_exit=post[old] if old and post and ZERO not in post else None,
                overlap_runs=len(overlap), overlap_rows=during.total() if overlap and rows else None,
                overlap_gids=len(during) if during and ZERO not in during else None,
                old_in_overlap=during[old] if old and during and ZERO not in during else None,
                first_post_launch_ms=next((ms(r[0]-launch) for r in rows if launch and r[0]>=launch), None))


def window(path, frames, channels, ids):
    meta = json.loads((path / "meta.json").read_bytes())
    marks, data = load(path, meta)
    graph = meta["graph"]
    intervals = ranges(graph, lambda counts: max(counts) > 1)
    first_id = len(ids)
    stats = [channel(path, meta, j, marks, rows, frames, ids) for j, rows in enumerate(data)]
    channels.extend(stats)
    observed = [g for g in ids[first_id:] if g["rows"]]
    old = [g for g in observed if g["matches_old"]]
    result = dict(run=path.name, error=meta["error"], markers_ns=marks,
                  count_verified=(path / "writers.count").is_file(),
                  sequence_by_gid=Counter(g["sequence"] for g in observed),
                  old_graph_absence_verified=sum(g["next_absent_end_ns"] is not None for g in old),
                  last_old_graph_ms=max((g["last_seen_from_exit_ms"] for g in old
                                         if g["last_seen_from_exit_ms"] is not None), default=None),
                  old_graph_absent_by_ms=max(g["absent_by_from_exit_ms"] for g in old)
                  if len(old) == 8 and all(g["absent_by_from_exit_ms"] is not None for g in old) else None,
                  capture=(path / "writers.gid").is_file(), queries=len(graph),
                  overlap_any=sum(max(g[2][:8]) > 1 for g in graph) if graph else None,
                  overlap_all=sum(min(g[2][:8]) > 1 for g in graph) if graph else None,
                  overlap_intervals_ns=intervals,
                  overlap_span_ms=ms(intervals[-1][1]-intervals[0][0]) if intervals else None,
                  max_gids_per_topic_in_overlap=max((s["overlap_gids"] for s in stats
                                                    if s["overlap_gids"] is not None), default=None),
                  topics_with_old_gid=sum(bool(s["old_gid"]) for s in stats))
    for key in ("primary", "secondary", "matched", "only_primary", "only_secondary", "primary_dup", "primary_back",
                "secondary_dup", "secondary_back", "publish_dup", "publish_back",
                "unlisted_samples", "unknown_gid", "post_exit", "old_after_exit",
                "over_limit", "negative_age"):
        result[key] = observed_count([s[key] for s in stats])
    for key in ("overlap_rows", "old_in_overlap"):
        values = [s[key] for s in stats if s["overlap_runs"]]
        result[key] = observed_count(values) if values else None
    return result


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("windows", type=Path, nargs="+")
    args = cli.parse_args()
    if len({p.name for p in args.windows}) != len(args.windows):
        cli.error("Provide distinct window names")
    args.out.mkdir()
    channels, ids = [], []
    with gzip.open(args.out / "writer_frames.csv.gz", "wt", encoding="utf8", newline="") as file:
        frames = csv.writer(file)
        frames.writerow("run topic take_ns wall_ns source_ns rx_ns stamp_us sample_us sequence gid "
                        "matches_old after_exit in_overlap apparent_ms outside_limit".split())
        summaries = [window(p, frames, channels, ids) for p in args.windows]
    for name, rows in (("writer_channels", channels), ("writer_ids", ids)):
        with (args.out / (name + ".csv")).open("x", encoding="utf8", newline="") as file:
            if rows:
                writer = csv.DictWriter(file, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
    (args.out / "writer_windows.json").write_text(json.dumps(summaries, indent=2) + "\n")


if __name__ == "__main__":
    main()
