"""Raw D3 event reduction and D2 fixed-input repeat. No summary as estimator input."""

from collections import Counter
from tools.calibration import sensitivity
from tools.calibration.common import SEAL
from tools.calibration.__main__ import simulation
from tools.m9_d3.audit import terminal
from .observer_replay import build, references, close
from .contract import (
    C,
    CHANNELS,
    D0,
    F,
    FAIL,
    IE,
    NA,
    PASS,
    Path,
    Q,
    ROOT,
    T,
    V,
    W,
    WARN,
    check,
    csv_rows,
    load,
    np,
    sha,
)


def rms(x):
    return float(np.sqrt(np.mean(np.sum(x * x, axis=1)))) if len(x) else None


def response(t, y, x, name):
    load = (t >= 6) & (t < (7 if name == "pulse" else 16))
    if not load.any() or not np.any(x[load]):
        return {}
    j = np.argmax(np.max(abs(x[load]), axis=0))
    ref = x[load, j]
    val = y[load, j]
    tt = t[load] - 6
    ret = dict(axis=int(j), remaining_rms=rms(y[(t >= 21) & (t < 24)]))
    if np.ptp(ref) < 1e-9:
        v = val / ref[0]

        def first(level):
            return min(tt[v >= level], default=None)

        p, q = first(0.1), first(0.9)
        last = max(np.flatnonzero(abs(v - 1) > 0.05), default=-1) + 1
        ret.update(
            t10=p,
            rise=q - p if q != None and p != None else None,
            settling=tt[last] if last < len(tt) and tt[-1] - tt[last] >= 1 else None,
            overshoot=max(0, max(v) - 1),
        )
    else:
        freqs = [0.05] if name == "slow" else [0.2, 0.7] if name == "combo" else [0.2]
        angles = 2 * np.pi * tt[:, None] * freqs
        X = np.column_stack([np.sin(angles), np.cos(angles), np.ones(len(tt))])
        coef = np.linalg.lstsq(X, np.c_[ref, val], rcond=None)[0]
        for i, f in enumerate(freqs):
            u, v = coef[i] + 1j * coef[i + len(freqs)]
            if abs(u) > 1e-9:
                ret[str(f) + "Hz"] = [abs(v / u), np.angle(v / u, deg=True)]
    return ret


def reduce_case(a, file, stage, spec, engine, detail):
    a.file(file)
    r = load(file)
    check(r["spec"] == spec and spec["identity"] == "synthetic_test_only", "D3 场景不符")
    h = r["observer"]
    body = r["body"]
    name = spec["name"]
    result = dict(stage=stage, name=name, group=spec.get("group"), section=spec["section"])
    raw = file.with_suffix(".npz")
    js = [np.linalg.eigvalsh(np.reshape(v, (3, 3))) for v in (body["J"], h["inertia_cg_frd_kg_m2"])]
    if any(v[0] <= 0 or v[2] > v[0] + v[1] for v in js):
        check(not raw.exists() and r["stage"] == "parameters", "非法惯量未被拒绝")
        return dict(result, outcome="invalid_inertia")
    check(a.file(raw) == r["sha256"], "D3 原始摘要错误")
    with np.load(raw, allow_pickle=False) as z:
        d = dict(z)
    plant, ev, tick, rr = (d[k] for k in ("plant", "event", "tick", "response"))
    check(
        np.isfinite(plant).all() and np.isfinite(ev).all() and np.all(np.diff(ev[:, 0]) >= 0),
        "D3 数据异常",
    )
    done = len(plant) == 2400
    check(done == r["completed"], "D3 终止记录不符")
    result.update(
        outcome="complete" if done else "stopped",
        resets=int(np.count_nonzero(rr[:, 1])),
        voltage_min=min(d["voltage"]),
        events=len(ev),
        duration_s=len(plant) * 0.01,
    )
    if not done:
        stop = terminal(d, r)
        a.tables["terminations"].append(stop)
        result["stop"] = stop["stop"]
    if detail:
        a.h = h
        a.summary["example"] = name
        a.summary["详例时基"] = "图与阶段按产生拍，age_us 使用虚拟时钟绝对 μs"
        a.summary["详例电压范围_V"] = [d["voltage"].min(), d["voltage"].max()]
        a.domain = "虚拟 μs，图以产生拍 t=0 s 为原点"
        a.windows = [
            (k, x, y, "D3 合同")
            for k, x, y in [
                ("预热", 0.1, 4),
                ("水平", 4, 6),
                ("动态", 6, 16),
                ("稳态", 13, 16),
                ("卸载", 16, 18),
                ("残留", 21, 24),
            ]
        ]
        for i, (e, b) in enumerate(zip(ev, rr)):
            if e[3] == 5:
                continue
            k = (Q, F, T, V, W)[int(e[3])]
            a.rows.append(
                dict(
                    topic=k,
                    wall_us=int(e[0]),
                    timestamp_sample=int(e[1]),
                    timestamp=int(e[2]),
                    _decision="accepted" if b[0] > 0 else "rejected",
                    _bad="",
                    _row=i,
                )
            )
        a.plot(
            "commands",
            np.arange(len(plant)) * 0.01,
            plant[:, 13:17],
            ["R", "P", "Y", "h"],
            "FRD 归一化",
            "产生拍 s",
        )
    reset_rows = np.flatnonzero(rr[:, 1])
    for i in reset_rows:
        a.tables["fault_events"].append(
            dict(
                event_id=len(a.tables["fault_events"]) + 1,
                stage=stage,
                name=name,
                row=i,
                start_us=int(ev[i, 0]),
                channel=int(ev[i, 3]),
                history_clear=True,
                reason=["", "断流", "保持到期", "源戳", "回退", "配对", "dt", "历史预算"][int(rr[i, 1])],
            )
        )
    for c, ch in enumerate(CHANNELS):
        label = ("NED", "FRD")[c]
        ix = np.flatnonzero((ev[:, 3] == 3 + c) & np.isin(rr[:, 0], [2, 3]))
        ok = rr[ix, 0] == 3
        ii = ix[ok]
        result[ch + "_n"] = len(ii)
        result[ch + "_rate"] = len(ii) / len(plant[:: 1 if c else 2])
        if not len(ix):
            for i in reset_rows:
                a.tables["recovery"].append(
                    dict(
                        stage=stage,
                        name=name,
                        row=i,
                        channel=ch,
                        first_init_us=None,
                        first_integral_us=None,
                        delay_us=None,
                    )
                )
            check(not r["metrics"][label]["integrated"], "积分数不符")
            continue
        u = rr[ix, 2].astype(int)
        q = rr[ix, 3].astype(int)
        prev = rr[ii, 13].astype(int)
        check(
            np.all(prev == ix[np.flatnonzero(ok) - 1]) and np.all(prev >= 0) and np.all(prev < ii),
            "保持链错误",
        )
        dt = ev[ii, 1] - ev[prev, 1]
        check(np.all((dt >= 2000) & (dt <= 50000)), "D3 dt")
        for j in (ix,):
            until = ev[j, 0].copy()
            until[np.flatnonzero(ok) - 1] = ev[ii, 0]
            for col, stream in [(2, 2)] if c else [(2, 1), (3, 0)]:
                sel = rr[j, col].astype(int)
                gap = ev[j, 1] - ev[sel, 1]
                check(
                    np.all(
                        (sel >= 0)
                        & (sel < j)
                        & (ev[sel, 3] == stream)
                        & (rr[sel, 0] == 1)
                        & (gap >= 0)
                        & (gap <= 60000)
                        & (until - ev[sel, 1] <= 150000)
                    ),
                    "D3 配对或前次预算",
                )
            check(
                np.all((until - ev[j, 1] <= 150000) & (ev[j, 1] <= ev[j, 2]) & (ev[j, 2] <= ev[j, 0])),
                "D3 测量超时",
            )
        rows = np.c_[
            ev[ix, 1], ~ok, ev[ix, 4:7], ev[q, 4:8] if not c else np.zeros((len(ix), 4)), ev[u, 4:7]
        ]
        cpp = engine(h, ch, rows)
        check(close(cpp, rr[ix, 4:13]), "D3 C++ 重放不符 " + name)
        result[ch + "_cpp_max"] = np.max(abs(cpp - rr[ix, 4:13]))
        k = tick[ii].astype(int)
        tt = k * 0.01
        y = cpp[ok, 6:9]
        applied = d["input"][k, 3 * c : 3 * c + 3]
        ext = np.linalg.solve(body["J"], applied.T).T if c else applied / body["mass"]
        eq = plant[k, 43 + 3 * c : 46 + 3 * c] - cpp[ok, :3]
        check(close(ext, d["external"][k, 3 * c : 3 * c + 3]), "真值不符")
        for typ, target in (("external", ext), ("equivalent", eq)):
            for window, lo, hi in (("total", 4, 24), ("steady", 13, 16), ("remaining", 21, 24)):
                mask = (tt >= lo) & (tt < hi)
                err = (y - target)[mask]
                val = rms(err)
                historical = r["metrics"][label][window][typ]
                check(
                    len(err) == historical["n"]
                    and (val is None or abs(val - historical["rmse"][-1]) < 1e-9),
                    "D3 窗口差异 " + name,
                )
                result[ch + "_" + typ + "_" + window] = val
                if len(err):
                    result[ch + "_" + typ + "_" + window + "_mae"] = np.linalg.norm(err, axis=1).mean()
                    if detail:
                        a.metrics[f"{name}/{ch}/{typ}/{window}"] = dict(
                            rmse=np.sqrt(np.mean(err**2, 0)), mae=np.mean(abs(err), 0), n=len(err)
                        )
        for i in reset_rows:
            first = ix[ix >= i]
            after = ii[ii >= i]
            a.tables["recovery"].append(
                dict(
                    stage=stage,
                    name=name,
                    row=i,
                    channel=ch,
                    first_init_us=ev[first[0], 0] if len(first) and rr[first[0], 0] == 2 else None,
                    first_integral_us=ev[after[0], 0] if len(after) else None,
                    delay_us=ev[after[0], 0] - ev[i, 0] if len(after) else None,
                )
            )
        if not len(ii):
            continue
        if stage == "standard" and spec["section"] in ("disturbance", "deterministic"):
            a.tables["response"].append(dict(name=name, channel=ch, **response(tt, y, ext, name)))
        if detail:
            py = references(h, ch, rows)
            check(close(cpp, py[:, :9]), "D3 Python 参考不符")
            a.summary[ch + "_max_abs"] = np.max(abs(py[:, :9] - cpp))
            for j, i in enumerate(ix):
                x = dict(
                    row=i,
                    channel=ch,
                    sample_us=int(tick[i]) * 10000,
                    source_us=int(ev[i, 1]),
                    input_us=int(ev[u[j], 1]),
                    q_us=int(ev[q[j], 1]) if not c else None,
                    gap_us=ev[i, 1] - ev[u[j], 1],
                    dt_s=(ev[i, 1] - ev[int(rr[i, 13]), 1]) * 1e-6 if ok[j] else 0,
                    init=not ok[j],
                    integrated=bool(ok[j]),
                    known=cpp[j, :3],
                    innovation=cpp[j, 3:6],
                    disturbance=cpp[j, 6:],
                    h=py[j, 9:],
                    held_row=int(rr[i, 13]),
                )
                a.tables["observer_replay"].append(x)
                a.tables["pairing_audit"].append(x)
                if ok[j]:
                    a.visible.append(x)
            a.plot(
                "truth" + str(c),
                tt,
                np.c_[y[:, 0], ext[:, 0], eq[:, 0]],
                ["估计 x", "外扰 x", "等效 x"],
                label + (" rad/s²" if c else " m/s²"),
                "产生拍 s",
            )
            if not c:
                a.plot("voltage", d["voltage"][k], y[:, 2], ["D"], "NED m/s²", "电压 V", scatter=True)
    return result


def d3(a, p):
    from .time_audit import audit_time

    a.kind = "D3"
    a.identity = "synthetic_test_only"
    a.visible = []
    engine = build(a)
    single = p.is_file()
    if single:
        f = p.with_suffix(".json")
        cases = [("standard", f, load(f)["spec"])]
    else:
        cases = []
        for stage in ("smoke", "pilot", "standard", "formal", "review"):
            root = p / stage
            a.file(root / "plan.json")
            plan = load(root / "plan.json")
            check(len(plan["cases"]) == len(list(root.glob("*/*.json"))), "D3 计划不完整")
            for spec in plan["cases"]:
                f = root / spec["section"] / (spec["name"] + ".json")
                check(root in f.resolve().parents, "场景路径错误")
                cases.append((stage, f, spec))
        a.file(p / "audit01/independent.json")
    for stage, f, spec in cases:
        detail = single or (stage == "standard" and f.stem == "reference")
        row = reduce_case(a, f, stage, spec, engine, detail)
        a.tables["trials"].append(row)
    rows = a.tables["trials"]
    audit_time(a)
    for stage in dict.fromkeys(x["stage"] for x in rows):
        sub = [x for x in rows if x["stage"] == stage]
        success = [x for x in sub if x["outcome"] == "complete"]
        stats = dict(Counter(r["outcome"] for r in sub))
        stats.update(
            planned=len(sub), no_updates=sum(not (x["position_n"] or x["attitude_n"]) for x in success)
        )
        for ch in CHANNELS:
            key = ch + "_equivalent_total"
            stats[ch + "_over"] = sum(
                x.get(key) != None and x[key] > C["exploration"][ch] for x in success
            )
            for g in sorted(set(x["group"] for x in success if x["group"])):
                vals = [x[key] for x in success if x["group"] == g and x.get(key) != None]
                if vals:
                    a.tables["groups"].append(
                        dict(
                            stage=stage,
                            group=g,
                            ch=ch,
                            n=len(vals),
                            p50=np.median(vals),
                            p95=np.percentile(vals, 95),
                            over=sum(v > C["exploration"][ch] for v in vals),
                        )
                    )
        a.summary[stage] = stats
    total = sum(x.get(ch + "_n", 0) for x in rows for ch in CHANNELS)
    a.summary["verified_integrations"] = total
    a.summary["max_cpp_delta"] = max(
        (x[k + "_cpp_max"] for x in rows for k in CHANNELS if k + "_cpp_max" in x), default=None
    )
    a.summary["recovery_unresolved"] = sum(x["first_integral_us"] is None for x in a.tables["recovery"])
    if not single:
        prior = load(p / "audit01/independent.json")
        old_stop = {x["name"]: (x["stop"], x["time_s"]) for x in prior["terminal_checks"]}
        check(
            all(old_stop.get(x["name"]) == (x["stop"], x["time_s"]) for x in a.tables["terminations"]),
            "历史停止条件或时刻不同",
        )
        check(
            total == prior["verified_integrations"]
            and len(rows) == prior["plans"]
            and len(a.tables["terminations"]) == len(prior["terminal_checks"]),
            "历史总量差异",
        )
    a.test(
        "A3",
        "轨迹与原始摘要",
        "计划和原始轨迹",
        "逐场闭合",
        len(rows),
        len(rows),
        PASS,
        "非法参数场另计",
        "trials.csv",
    )
    a.test(
        "D3",
        "模拟身份与非法惯量",
        "场景记录",
        "合成身份，非法张量拒绝",
        len(rows),
        len(rows),
        PASS,
        "非 P1 实测",
        "trials.csv",
    )
    a.test(
        "F3",
        "D3 五流 C++ 复算",
        "事件及实际选择",
        "完整双精度合同",
        total,
        total,
        PASS if total else IE,
        "限五流，详例另有 Python",
        "trials.csv",
    )
    a.test(
        "E3",
        "历史配对及保持预算",
        "事件号与各时间",
        "无超时或未来",
        total,
        total,
        PASS if total else IE,
        "限模拟序列",
        "trials.csv",
    )
    over = sum(s.get(k + "_over", 0) for s in a.summary.values() if isinstance(s, dict) for k in CHANNELS)
    a.test(
        "G3",
        "模拟五流恢复",
        "重置和初始化事件",
        "无旧保持",
        len(a.tables["recovery"]),
        len(a.tables["fault_events"]),
        (
            IE
            if not a.tables["fault_events"]
            else WARN if any(x["first_integral_us"] is None for x in a.tables["recovery"]) else PASS
        ),
        "仅模拟门控，未恢复事件保留",
        "recovery.csv",
    )
    a.test(
        "H3",
        "D3 等效向量 RMSE 探索",
        "真值与有效积分",
        "0.10 / 0.01",
        over,
        len(rows),
        (
            WARN
            if over
            else (
                IE
                if not total
                or not any(
                    x.get("position_equivalent_total") != None
                    and x.get("attitude_equivalent_total") != None
                    and x["outcome"] == "complete"
                    for x in rows
                )
                else PASS
            )
        ),
        "仅完成场次，两通道可重叠，不外推",
        "trials.csv",
        "通道场次",
    )
    a.test("C3", "控制写端", "实际节点", "无", None, 0, NA, "数字仿真无 ROS 节点", "trials.csv")
    valid = [
        r
        for r in rows
        if r.get("position_equivalent_total") != None and r.get("attitude_equivalent_total") != None
    ]
    if valid:
        a.plot(
            "model",
            range(len(valid)),
            [
                [r["position_equivalent_total"] / 0.1, r["attitude_equivalent_total"] / 0.01]
                for r in valid
            ],
            ["NED", "FRD"],
            "等效 RMSE / 预算",
            "场次索引",
            "[4,24) s",
            True,
        )


def d2(a, p):
    a.kind = "D2"
    a.identity = "synthetic_test_only"
    a.domain = "固定日志回放与人工扫描分组"
    a.visible = []
    dst = a.out / "repeat"
    dst.mkdir()
    sensitivity.study(dst, *simulation(), D0, SEAL, ROOT / "output/m9-d1.1/delivery/trace")
    files = ["sweep.csv", "ranking_5pct.csv", "rejected.csv", "study.json"]
    comparisons = {k: sha(dst / k) == a.file(p / k) for k in files}
    a.summary["D2 重算同摘要"] = comparisons
    old, new = [load(folder / "study.json") for folder in (p, dst)]
    a.summary["新增来源"] = sorted(new["sources_sha256"].keys() - old["sources_sha256"].keys())
    a.summary["数值同一"] = all(new[k] == v for k, v in old.items() if k != "sources_sha256")
    a.summary["秩"] = {
        label: {ch: {k: v["rank"] for k, v in d.items()} for ch, d in x["spectra"].items()}
        for label, x in new["datasets"].items()
    }
    for path in new["sources_sha256"]:
        a.file(Path(path))
    rows = list(csv_rows(dst / "sweep.csv"))
    scale = [float(r["disturbance_max"]) for r in rows if r["case"] in ("mass_and_D_T", "J_and_torque")]
    diag = [
        r
        for r in rows
        if r["case"] == "diagonal_only" and r["dataset"] == "synthetic" and r["window"] == "excitation"
    ]
    a.summary.update(scale_max=max(scale), diagonal_rms=float(diag[0]["disturbance_rms"]), rows=len(rows))
    a.test(
        "F4",
        "D2 固定输入重算",
        "历史与人工分组",
        "四项同摘要",
        comparisons,
        len(rows),
        (
            PASS
            if all(comparisons.values())
            else WARN if a.summary["数值同一"] and all(comparisons[k] for k in files[:3]) else FAIL
        ),
        "文件摘要与数值差异分列",
        "repeat/study.json",
    )
    for cat, desc in [
        ("A", "历史输入摘要"),
        ("B", "固定时序"),
        ("D", "标定身份"),
        ("E", "历史配对"),
        ("G", "故障恢复"),
    ]:
        applicable = cat in "AD"
        a.test(
            cat + "4",
            desc,
            "D2 原始依赖",
            "冻结设计",
            None,
            len(rows),
            PASS if applicable else NA,
            "复用 D2 来源及夹具校验" if applicable else "固定输入研究未模拟节点",
            "repeat/study.json",
        )
    a.test("C4", "控制写端", "节点", "无", None, 0, NA, "仅固定输入扫描", "repeat/sweep.csv")
    a.plot(
        "model",
        range(len(rows)),
        [float(r["disturbance_rms"]) / (0.1 if r["channel"] == "position" else 0.01) for r in rows],
        ["扰动增量"],
        "RMS / 示例预算",
        "扫描行号",
        "各窗口见 sweep.csv",
        True,
    )
