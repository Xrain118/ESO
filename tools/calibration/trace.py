"""Fixed T10 experiment. A recorder clock is only an ordering witness."""

import csv
import io
import subprocess
import tarfile
from collections import Counter, deque
from pathlib import Path

import numpy as np

from . import logs, streams
from .common import HOME, ROOT, check, save, sha, table, write
from .profile import attitude
from .streams import H, T, V, W

ARCHIVE = HOME / "ESO-artifacts/simple-quadcopter-20261130/docs/evidence/t10/x500-t10.tar.gz"
INPUT_SHA = "25620e98c88599e4c8ba98caea72c5ee519b11aefdc8652b87e53f4d8c3cbfb1"
BASELINE = dict(
    pairs="889512884ec1ab5424de15ae45f1858e81c2e96311f5e83d64fdb2f9cedee907",
    status_delta="4e510be492c1ab1d2681786726d84308f4ac4929317dcdc89757bfc42a8c37c1",
)


def observer_order(rows, tol):
    """Independent T10 Python probe, not the shadow process."""
    recent = deque(maxlen=64)
    pairs = {}
    for line, r in enumerate(rows, 2):
        t = int(r["sample_us"])
        if r["topic"] == T:
            recent.append((t, line))
        if r["topic"] == W:
            pairs[t] = (
                line,
                *next(((s, n) for s, n in reversed(recent) if 0 <= t - s <= tol), (None, None)),
            )
    return pairs


def replay(exe, events, h):
    # Retain recorder ns spacing, never subtract PX4 sample time from it.
    raw = f"{h['match_tolerance_us']} {1000 * h['input_timeout_us']}\n"
    raw += "".join(f"{kind} {t} {ns}\n" for ns, kind, t in events)
    data = subprocess.check_output([exe], text=True, input=raw)
    return dict(tuple(map(int, line.split())) for line in data.splitlines())


def swapped(events):
    """Swap only adjacent equal-stamp gyro/torque events in the two-topic projection.
    No target status or mismatch list participates in this operation.
    """
    out = events.copy()
    for i in range(1, len(events)):
        a, b = events[i - 1], events[i]
        if a[1] != b[1] and a[2] == b[2]:
            out[i - 1] = (a[0], b[1], b[2])
            out[i] = (b[0], a[1], a[2])
    return out


def trace(out, h, mark):
    check(sha(ARCHIVE) == INPUT_SHA, "T10 归档摘要不符")
    bag = out / "dds"
    bag.mkdir()
    with tarfile.open(ARCHIVE) as arc:
        for name in ("metadata.yaml", "dds_0.db3"):
            with (bag / name).open("xb") as f:
                f.write(arc.extractfile("dds/" + name).read())
        probe = observer_order(
            csv.DictReader(io.TextIOWrapper(arc.extractfile("dds_arrivals.csv"))),
            h["match_tolerance_us"],
        )
    raw = list(streams.bag(bag, True, with_record_ns=True))
    summary = logs.analyze(
        (e for _, e in raw), h, out, window=(42964000, 54964000), tau=[0.0125, 0.025], watermark=mark
    )
    fingerprints = {k: sha(out / (k + ".csv")) for k in BASELINE}
    check(fingerprints == BASELINE, "D1 原始回放已变化，停止沿用原差异结论")
    events, idx, states = [], {}, {}
    position_samples = set()
    for i, (ns, (k, t, pub, _, r)) in enumerate(raw):
        if k == V:
            position_samples.add(t)
        if k in (T, W):
            check((k, t) not in idx, "重复采样戳")
            idx[k, t] = i
            events.append((ns, "W" if k == W else "T", t))
        if (
            k == H
            and r["active_mode"] == 1
            and r["input_valid"]
            and not r["fault_flags"]
            and (r["attitude_eso_status"] == 1 and r["fixture_watermark"] == mark)
        ):
            key = int(r["attitude_eso_timestamp_sample"])
            states.setdefault(key, []).append((pub, int(r["attitude_eso_torque_timestamp_sample"])))
    exe = out / "pair_oracle"
    inc = ROOT / "src/pregme_core/include"
    subprocess.run(
        ["g++", "-std=c++17", "-I", inc, Path(__file__).parent / "bridge/pair.cpp", "-o", exe],
        check=True,
    )
    original = replay(exe, events, h)
    flipped = replay(exe, swapped(events), h)
    torques = [t for _, kind, t in events if kind == "T"]
    previous = dict(zip(torques[1:], torques))
    with (out / "pairs.csv").open(encoding="utf-8-sig") as f:
        pairs = {
            int(r["sample_us"]): int(r["input_us"])
            for r in csv.DictReader(f)
            if r["channel"] == "attitude"
        }
    with (out / "status_delta.csv").open(encoding="utf-8-sig") as f:
        delta = list(csv.DictReader(f))
    rows, counts = [], Counter()
    for line, row in enumerate(delta, 2):
        t = int(row["sample_us"])
        if row["topic"] != W:
            check(
                not int(row["actuation_delta_us"]) and not int(row["orientation_delta_us"]),
                "发现平动差异，不能归入转动实验",
            )
            continue
        b = pairs[t]
        check(original[t] == b, "C++ 记录顺序结果未复现")
        counts["gyro_compared"] += 1
        n = b - int(row["actuation_delta_us"])
        check(any(x == n for _, x in states[t]), "状态配对戳无法追溯")
        if b == n:
            counts["matching_changed_by_swap"] += int(flipped[t] != n)
            continue
        check(len(states[t]) == 1, "同一采样对应多条状态")
        pub = states[t][0][0]
        gi, ti = idx[W, t], idx[T, t]
        pi = idx[T, previous[t]]
        check(
            {b, n} == {t, previous[t]} and max(t - b, t - n) <= h["match_tolerance_us"], "非相邻或超窗"
        )
        check(all(raw[j][1][2] == raw[j][1][1] for j in (gi, ti, pi)), "非同拍发布")
        gl, probe_stamp, tl = probe.get(t, (None, None, None))
        witness = (
            "node" if probe_stamp == n else "bag" if probe_stamp == b else "other" if gl else "absent"
        )
        counts["probe_" + witness] += 1
        counts["same_in_bag" if b == t else "previous_in_bag"] += 1
        counts["swap_reproduced"] += int(flipped[t] == n)
        counts[f"delta_{b - n}_us"] += 1

        def u(s):
            omega = raw[gi][1][4]["xyz"].astype(float)
            torque = raw[idx[T, s]][1][4]["xyz"].astype(float)
            return attitude(h, omega, torque)

        diff = u(b) - u(n)
        rows.append(
            [
                line,
                pub,
                t,
                b,
                n,
                b - n,
                previous[t],
                gi + 1,
                ti + 1,
                pi + 1,
                raw[gi][0],
                raw[ti][0],
                raw[ti][0] - raw[gi][0],
                original[t],
                flipped[t],
                gl,
                tl,
                probe_stamp,
                witness,
                *diff,
                float(np.linalg.norm(diff)),
            ]
        )
    table(
        out / "mismatches.csv",
        [
            "delta_line",
            "status_pub_us",
            "gyro_us",
            "bag_torque_us",
            "status_torque_us",
            "bag_minus_status_us",
            "previous_torque_us",
            "gyro_index",
            "torque_index",
            "prev_index",
            "gyro_record_ns",
            "torque_record_ns",
            "torque_minus_gyro_ns",
            "cpp_bag_us",
            "cpp_swap_us",
            "probe_gyro_line",
            "probe_torque_line",
            "probe_pair_us",
            "probe_agrees",
            "delta_known_x",
            "delta_known_y",
            "delta_known_z",
            "norm_rad_s2",
        ],
        rows,
    )
    absent = [
        [t, p, s, "no_gyro" if (W, t) not in idx else "no_replay_pair"]
        for t, group in states.items()
        if t not in pairs
        for p, s in group
    ]
    table(
        out / "unmatched_gyro.csv", ["gyro_us", "status_pub_us", "status_torque_us", "reason"], absent
    )
    with (out / "status_unmatched.csv").open(encoding="utf-8-sig") as f:
        unmatched = Counter()
        for row in csv.DictReader(f):
            k = row["topic"]
            t = int(row["sample_us"])
            present = (k, t) in idx if k == W else t in position_samples
            unmatched[k + ("_reset_or_no_pair" if present else "_sample_absent")] += 1
    check(
        len(absent) == sum(n for key, n in unmatched.items() if key.startswith(W)), "未对照计数不一致"
    )
    results = dict(
        unmatched=dict(unmatched),
        archive_sha256=INPUT_SHA,
        d1_sha256=fingerprints,
        history_sha256=sha(inc / "pregme_core/sample_history.hpp"),
        compared=len(delta),
        mismatches=len(rows),
        unmatched_gyro=len(absent),
        unmatched_by_reason=dict(Counter(a[-1] for a in absent)),
        **counts,
        record_gap_ns_min_median_max=np.percentile([abs(r[12]) for r in rows], [0, 50, 100]),
        known_norm_median_p95_max=np.percentile([r[-1] for r in rows], [50, 95, 100]),
    )
    check(len(rows) == summary["pair_mismatches"], "差异清单不完整")
    save(out / "trace.json", results)
    write(
        out / "trace.md",
        f"""# T10 配对时序核查

D1 的 pairs.csv 和 status_delta.csv 已逐字节复现。共 {len(delta)} 个可对照通道状态，其中 {counts["gyro_compared"]} 个转动状态。{len(rows)} 处差异全部涉及同拍与相邻上一拍力矩，两帧均在原包内且满足采样窗。另有 {len(absent)} 个有效转动状态未形成对照，单列 unmatched_gyro.csv。

按录包顺序运行项目 C++ SampleHistory 与原复算一致。仅交换两话题投影中相邻同戳的处理先后，{counts["swap_reproduced"]} 处差异可复现节点选值，同时使原本一致的 {counts["matching_changed_by_swap"]} 处不再一致。因此保留原始录包顺序。独立探针分别与节点、录包一致 {counts["probe_node"]}、{counts["probe_bag"]} 处，缺记录 {counts["probe_absent"]} 处。

mismatches.csv 的 index 从 1 起按已解码话题计，录包时间为 ns，源戳为 μs。角加速度差为两种力矩选择对应的瞬时 known_input 差，非当拍 ESO 积分误差。时间差异可由输入可见顺序解释。历史包没有节点回调全序，不能排除该订阅者局部丢帧。
""",
    )
    return results
