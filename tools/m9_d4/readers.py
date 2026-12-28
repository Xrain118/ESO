"""Offline only. Preserve record order, provenance and empty fields."""

import dataclasses
import zipfile
import zlib
from tools.calibration import replay
from tools.calibration.__main__ import simulation
from .contract import (
    C,
    D0,
    H,
    HOME,
    MSG,
    PRIMARY,
    ROOT,
    S,
    SAFETY,
    TOPICS,
    V,
    check,
    csv_rows,
    defaultdict,
    hardware,
    json,
    load,
    profile,
    re,
)

SEAL_SHA = "09a7f7b2ce50d52369df6dad51b90380ee0d1300a676e7cb1ed1e83016746e1d"
EXTRA = (
    "battery_status",
    "actuator_motors",
    "actuator_outputs",
    "actuator_servos",
    "vehicle_land_detected",
    "esc_status",
)
ALIASES = {
    "vehicle_local_position": V,
    "vehicle_status": S,
    "vehicle_status_v1": S,
    "/eso/pregme/status": H,
}


def native(x):
    if hasattr(x, "tolist"):
        return x.tolist()
    return x


def expand(r):
    arrays = defaultdict(dict)
    for k in list(r):
        m = re.fullmatch(r"(.+)\[(\d+)\]", k)
        if m:
            arrays[m[1]][int(m[2])] = r.pop(k)
    for k, v in arrays.items():
        check(k not in r and set(v) == set(range(len(v))), "稀疏数组 " + k)
        r[k] = [v[i] for i in range(len(v))]
    return r


def events(path):
    for row in csv_rows(path):
        name = row.pop("topic", H).removeprefix("/fmu/out/")
        name = ALIASES.get(name, name)
        check(
            name in TOPICS + EXTRA + ("tick", "mode") or name.startswith("/fmu/in/"), "未知话题 " + name
        )
        r = {"topic": name}
        for k, v in row.items():
            if not v:
                continue
            if k in (
                "session",
                "fixture_id",
                "parameter_set_sha256",
                "fixture_watermark",
                "reason",
                "publisher",
                "identity",
                "decision",
                "event",
                "clock_domain",
            ):
                r[k] = v
            elif v.startswith("["):
                r[k] = json.loads(v)
            elif (
                "timestamp" in k
                or k.endswith(("_us", "_ns", "_count", "_flags"))
                or k in ("seq", "epoch")
            ):
                r[k] = int(v)
            elif v.lower() in ("true", "false"):
                r[k] = int(v.lower() == "true")
            else:
                r[k] = int(v) if re.fullmatch("-?[0-9]+", v) else float(v)
        check("timestamp" in r, "CSV 缺 timestamp")
        if name == H:
            check(set(SAFETY + ["fault_flags", "input_valid"]) & r.keys(), "无法识别状态 CSV")
        yield expand(r)


def bag(a, path, old):
    from rosbags.rosbag2 import Reader
    from rosbags.typesys import get_types_from_msg, get_typestore, Stores

    lib = get_typestore(Stores.EMPTY)
    px = HOME / ("px4_ros2_ws" if old else "px4_ros2_ws_v118") / "src/px4_msgs/msg"
    with Reader(path) as reader:
        names = {}
        for c in reader.connections:
            if c.topic.startswith("/fmu/in/"):
                names[c.id] = c.topic
                continue
            name = c.topic.removeprefix("/fmu/out/")
            if c.topic == "/eso/pregme/status":
                name = H
            elif not c.topic.startswith("/fmu/out/"):
                continue
            if old:
                name = ALIASES.get(name, name)
            if name not in TOPICS + EXTRA:
                continue
            typ = (
                "PregmeStatus"
                if name == H
                else "".join(k.capitalize() for k in re.sub("_v[14]$", "", name).split("_"))
            )
            package = "eso_interfaces" if name == H else "px4_msgs"
            check(c.msgtype == package + "/msg/" + typ, "消息类型不符 " + c.topic)
            for sub in (["EscReport"] if name == "esc_status" else []) + [typ]:
                src = MSG if name == H else px / (sub + ".msg")
                a.file(src)
                lib.register(get_types_from_msg(src.read_text(), package + "/msg/" + sub))
            names[c.id] = name
        check(names, "bag 无支持话题，检查版本")
        active = [c for c in reader.connections if c.id in names]
        counts = defaultdict(int)
        for c, ts, data in reader.messages(connections=active):
            counts[c.id] += 1
            topic = names[c.id]
            if topic.startswith("/fmu/in/"):
                a.writers.append(dict(topic=topic, event="message", bag_ns=ts, publisher="unknown"))
                continue
            m = lib.deserialize_cdr(data, c.msgtype)
            row = {
                f.name: native(getattr(m, f.name))
                for f in dataclasses.fields(m)
                if not f.name.startswith("_")
            }
            if "esc" in row:
                row["esc"] = [
                    {
                        f.name: native(getattr(i, f.name))
                        for f in dataclasses.fields(i)
                        if not f.name.startswith("_")
                    }
                    for i in m.esc
                ]
            yield dict(row, topic=topic, bag_ns=ts)
        if any(c.msgcount != counts[c.id] for c in active):
            a.issues.append("bag 元数据计数不一致")


def ulog(a, p):
    from pyulog import ULog

    log = ULog(str(p))
    rows = []
    for d in log.data_list:
        name = ALIASES.get(d.name, d.name)
        if d.multi_id or name not in TOPICS + EXTRA:
            continue
        for i in range(len(d.data["timestamp"])):
            rows.append(expand(dict({k: native(v[i]) for k, v in d.data.items()}, topic=name)))
    if log.file_corruption:
        a.issues.append("ULog 损坏")
    a.summary["ULog 丢失段 ms"] = [d.duration for d in log.dropouts]
    if log.dropouts:
        a.issues.append("ULog dropout")
    return sorted(rows, key=lambda x: x["timestamp"])


def seal(a, p):
    check(a.file(p) == SEAL_SHA, "封板包摘要不符")
    with zipfile.ZipFile(p) as z:
        d = json.loads(
            zlib.decompress(z.read(next(k for k in z.namelist() if k.endswith("/raw/long.z"))))
        )
    a.kind = "M0"
    a.domain = "Agent μs，独立订阅单调 ns"
    a.identity = "hardware_mode0"
    lo, hi = d["start"], d["goals"][0]
    check(d["complete"] and d["finish"] >= hi and d["names"] == list(TOPICS[:8]), "封板不完整")
    graphs = [r for r in d["graph"] if lo <= r[0] < hi]
    a.summary.update(graph_checks=len(graphs), writer_hits=sum(bool(r[2]) for r in graphs))
    for i, t, w, s, *v in d["rows"]:
        if not lo <= t < hi and not (i == 8 and t < lo):
            continue
        r = dict(topic=TOPICS[i], wall_us=w, steady_us=t // 1000, timestamp=s)
        if t < lo:
            r["warmup"] = True
        if i < 8 and TOPICS[i] in PRIMARY:
            r["timestamp_sample"] = v[0]
        if i == 8:
            r.update(
                zip(
                    "remote_timestamp observed_offset estimated_offset round_trip_time source_protocol".split(),
                    v,
                )
            )
        if i == 9:
            r.update(
                active_mode=v[0],
                requested_mode=v[1],
                unsafe_flags=any(v[2:8]),
                fault_flags=v[8],
                validity_flags=v[9],
                reset_count=v[10],
                reset_reason_flags=v[11],
                reason=v[12],
            )
        a.rows.append(r)


def trial(a, p):
    a.kind = "D0"
    ledger = D0 / "docs/evidence/m9_d0/SHA256SUMS.txt"
    a.file(ledger)
    known = {k: v for v, k in (x.split(maxsplit=1) for x in ledger.read_text().splitlines())}
    verified = True
    for name in (
        "summary.json",
        "cases.json",
        "graph.json",
        "publishers.log",
        "synthetic.yaml",
        "injections.csv",
        "isolation.json",
    ):
        k = p.name + "/" + name
        if name == "injections.csv" and not (p / name).exists() and k not in known:
            continue
        if a.file(p / name) != known.get(k):
            verified = False
    s = load(p / "summary.json")
    cases = load(p / "cases.json")
    graphs = load(p / "graph.json")
    check(s["scope"] == "offline synthetic only", "错误隔离身份")
    a.identity = "host_isolated_replay" if verified else "synthetic_test_only"
    if not verified:
        a.issues.append("D0 与归档摘要不符")
    a.life = verified
    a.h = hardware(profile.read(p / "synthetic.yaml"))
    for line in (p / "publishers.log").read_text().splitlines():
        op, name, *v = line.split()
        a.writers.append(dict(event=op, topic=name, publisher="eso"))
        if op != "publish" or name != "/eso/pregme/status":
            continue
        check(len(v) == 19, "D0 发送记录截断")
        r = dict(
            topic=H,
            timestamp=int(v[0]),
            active_mode=int(v[1]),
            requested_mode=int(v[2]),
            output_enabled=int(v[3]),
            offboard_preparing=int(v[4]),
            thrust_setpoint_frd=list(map(float, v[5:8])),
            torque_setpoint_frd=list(map(float, v[8:11])),
        )
        r.update(
            zip(
                (
                    "input_valid eso_update_count fault_flags position_eso_timestamp_sample position_eso_thrust_timestamp_sample "
                    "position_eso_attitude_timestamp_sample attitude_eso_timestamp_sample attitude_eso_torque_timestamp_sample"
                ).split(),
                map(int, v[11:]),
            )
        )
        a.rows.append(r)
    first = [
        dict(
            case=v["case"],
            ok=bool(
                v["pos"]
                and v["att"]
                and v["count"] == cases[i - 1]["count"]
                and not cases[i - 1]["pos"]
                and not cases[i - 1]["att"]
                and not v["end_fault"]
            ),
        )
        for i, v in enumerate(cases)
        if v["case"].endswith("_first")
    ]
    a.tables["cases"] = cases
    a.summary.update(
        status_sent=len(a.rows),
        status_received=s["status_received"],
        graph_checks=len(graphs),
        graph_hits=sum(bool(g[1] or g[2]) for g in graphs),
        commands=s["commands"],
        control_publishers=s["control_publishers"],
        first=first,
        profile_sha256=s["profile_sha256"],
        subscriber_visible=s["position_integrated"] + s["attitude_integrated"],
    )
    a.summary.update(
        subscriber_updates=s["updates"],
        sender_minus_subscriber=a.rows[-1]["eso_update_count"] - s["updates"],
    )
    if (
        len(a.rows) != s["status_sent"]
        or len(graphs) != s["graph_checks"]
        or s["profile_sha256"] != a.h["parameter_set_sha256"]
        or s["updates"] not in {x["eso_update_count"] for x in a.rows}
    ):
        a.issues.append("D0 汇总不一致")
    if (p / "injections.csv").exists():
        for x in csv_rows(p / "injections.csv"):
            name = TOPICS[int(x["stream"])]
            r = dict(topic=name, wall_us=int(x["wall_us"]), timestamp=int(x["publication"]))
            if name in PRIMARY:
                r["timestamp_sample"] = int(x["stamp"])
            a.rows.append(r)
        a.domain = "Agent μs，注入侧墙钟"
    else:
        a.info["injection"] = "早期轮次未保存注入 CSV"


def ingest(a, p):
    if p.suffix == ".zip":
        return seal(a, p)
    if p.is_dir() and (p / "publishers.log").exists():
        return trial(a, p)
    if p.is_dir() and (p / "pairs.csv").exists() and (p / "dds").is_dir():
        a.trace = p
        p = p / "dds"
    main = (
        [p]
        if p.is_file()
        else [
            q
            for q in sorted(p.iterdir())
            if q.suffix in (".yaml", ".mcap", ".db3", ".csv") and q.is_file()
        ]
    )
    check(main, "无可读输入")
    for f in main:
        a.file(f)
    if p.suffix == ".ulg":
        a.kind = "ULog"
        a.domain = "PX4 启动 μs，仅发布顺序"
        if a.file(p) == "407683e2df5e43ce58ac2382b8f1cc6f5f2cb4d5ffc44107735186c047c3cf5d":
            a.h, a.mark = simulation()
            a.file(ROOT / "config/shadow_x500.yaml")
            a.identity = "historical_sitl"
        a.rows = ulog(a, p)
    elif p.suffix == ".csv":
        a.kind = "CSV"
        a.rows = list(events(p))
    elif p.is_dir() or p.suffix in (".db3", ".mcap"):
        old = any(a.file(q) == replay.LEDGER["dds/dds_0.db3"] for q in main)
        a.kind = "T10" if old else "bag"
        if old:
            a.identity = "historical_sitl"
            a.h, a.mark = simulation()
            a.file(ROOT / "config/shadow_x500.yaml")
            a.domain = "SITL μs，bag ns 仅排序"
        a.rows = list(bag(a, p, old))
    else:
        raise ValueError("不支持输入 " + str(p))
    check(a.rows, "空日志或无匹配话题")


def evidence(a, p, args):
    e = a.evidence
    if args.profile:
        a.file(args.profile)
        try:
            params = profile.read(args.profile)
            h = hardware(params)
            a.info["initial_mode"] = params["mode"]
            check(not a.h or h == a.h, "覆盖历史标定")
            a.h = h
        except (KeyError, ValueError, TypeError) as exc:
            a.info["bad_profile"] = str(exc)
    row_ids = {r["identity"] for r in a.rows if r.get("identity")}
    if a.kind == "CSV" and row_ids == {"synthetic_test_only"}:
        a.identity = "synthetic_test_only"
    if args.evidence:
        a.file(args.evidence)
        e = a.evidence = load(args.evidence)
        identity = e["identity"]
        check(identity in C["identity"], "未知来源身份")
        bindings = e.get("sha256", {})
        files = {f.name: d for f, d in a.files.items() if f == p or p in f.parents}
        bound = bool(files) and all(bindings.get(k) == v for k, v in files.items())
        if "publishers" in e and not bound:
            a.writers.extend(e["publishers"])
        if not bound:
            a.issues.append("证据清单与输入不匹配")
        if a.identity not in ("unknown", identity) or row_ids - {identity}:
            a.info["mixed"] = True
        if identity.startswith("hardware"):
            if any(x.get("active_mode") == 1 for x in a.rows) and identity == "hardware_mode0":
                a.info["mixed"] = True
            if identity == "hardware_mode1" and (
                not args.profile
                or a.h.get("identity") != "measured_frd"
                or e.get("profile_sha256") != a.file(args.profile)
                or not any(x.get("active_mode") == 1 for x in a.rows)
            ):
                bound = False
            if a.h.get("identity") == "synthetic_test_only" or any(
                "synthetic" in r.get("fixture_watermark", "").lower() for r in a.rows
            ):
                a.info["mixed"] = True
            bound = (
                bound
                and all(
                    e.get(k) for k in ("vehicle", "session", "method", "software", "messages", "reviewer")
                )
                and bool(re.fullmatch("[a-f0-9]{64}", e.get("binary_sha256", "")))
            )
        if bound and not a.info.get("mixed") and a.kind not in ("D3", "D2"):
            a.identity = identity
            a.domain = e.get("domain", a.domain)
            a.writers.extend(e.get("publishers", []))
            a.life = bool(
                e.get("lifecycle_complete") is True
                and e.get("process_start_us")
                and e.get("process_end_us", 0) > e["process_start_us"]
                and a.writers
            )
            if a.life and a.kind != "D0":
                status_times = [r["timestamp"] for r in a.rows if r["topic"] == H]
                a.life = bool(
                    status_times
                    and min(status_times) >= e["process_start_us"]
                    and max(status_times) <= e["process_end_us"]
                    and all(x.get("publisher") and x.get("topic") and x.get("event") for x in a.writers)
                )
            a.clock_exact = (
                a.kind == "CSV" and e.get("domain") == "agent_us" and e.get("same_process") is True
            )
        elif not bound:
            a.issues.append("身份依据不足")
    if len(row_ids) > 1:
        a.info["mixed"] = True
    for r in a.rows:
        if r["topic"].startswith("/fmu/in/"):
            a.writers.append(r)
        if r.get("clock_domain") and r["clock_domain"] != a.domain:
            a.issues.append("时间域冲突")
    if a.identity.startswith("hardware") and (row_ids - {"hardware_mode0", "hardware_mode1"}):
        a.info["mixed"] = True
    if a.h.get("identity") == "measured_frd" and a.identity in (
        "synthetic_test_only",
        "historical_sitl",
        "host_isolated_replay",
    ):
        a.info["mixed"] = True
