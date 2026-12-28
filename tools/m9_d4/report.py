"""Portable Chinese Markdown, inline SVG and standalone HTML."""

import html
import mistune
from .contract import C, CHANNELS, PIN, np, re, save, tab, text, write

TITLES = dict(
    frequency="输入频率",
    gaps="缺帧候选分布",
    age="各通道时龄分布",
    sync="DDS 对时",
    mode="模式及有效状态",
    fault="故障位变化",
    pairing="输入配对差",
    dt="两路积分周期",
    commands="原生推力与三轴力矩",
    known0="平动已知输入",
    known1="转动已知输入",
    innovation0="速度创新",
    innovation1="角速度创新",
    disturbance0="平动扰动估计",
    disturbance1="转动扰动估计",
    recovery="首次故障恢复局部",
    psd0="平动扰动功率谱",
    psd1="转动扰动功率谱",
    voltage="电压与垂向扰动",
    model="参数及动力失配",
    truth0="平动真值对照",
    truth1="转动真值对照",
    coverage="字段及有效覆盖",
    evidence="判定分布",
)
COLORS = ["#106390", "#bd4c19", "#168164", "#7f52af", "#495d70", "#bd9236"]


def plots(a):
    inputs = a.tables["time_audit"][:10]
    for key, f, unit in (
        ("frequency", "hz", "Hz"),
        ("gaps", "gap_events", "候选段"),
        ("coverage", "coverage", "比例"),
    ):
        data = [(i, r[f]) for i, r in enumerate(inputs) if r["n"] and r[f] != None]
        if data:
            a.plot(key, *zip(*data), [unit], unit, "通道索引 0–9（同表）", scatter=True)
    ages = [(i, v["age_us"]) for i, v in enumerate(inputs) if v["age_us"]]
    if ages:
        a.plot("age", *zip(*ages), ["P50", "P95", "P99", "max"], "μs", "通道索引", scatter=True)
    if a.kind == "D3" and a.tables["recovery"]:
        event = next(
            (r for r in a.tables["recovery"] if r["name"] == "burst" and r["first_integral_us"]), None
        )
        if event:
            t = event["first_integral_us"]
            ts = [t - event["delay_us"], event["first_init_us"], t]
            if all(ts):
                a.plot(
                    "recovery",
                    [(x - 100000000) / 1e6 for x in ts],
                    [0, 1, 2],
                    ["清空 / 初始 / 积分"],
                    "事件序号",
                    "接收 s",
                    "burst " + event["channel"],
                    True,
                )
    vals = [sum(c["verdict"] == k for c in a.checks) for k in C["priority"]]
    a.plot("evidence", range(6), vals, ["项目数"], "项", "判定索引 0–5 按优先级", scatter=True)
    status = getattr(a, "status", [])
    for key, fields in (
        ("mode", ["active_mode", "input_valid"]),
        ("fault", ["fault_flags"]),
        ("commands", ["native_thrust_setpoint_frd", "native_torque_setpoint_frd"]),
    ):
        rows = [r for r in status if all(k in r and k not in r["_nf"] for k in fields)]
        if not rows:
            continue
        if key == "commands":
            y = [[r[fields[0]][2], *r[fields[1]]] for r in rows]
            labels = ["Tz", "R", "P", "Y"]
        else:
            y = [[r[k] for k in fields] for r in rows]
            labels = fields
        a.plot(
            key,
            [r["timestamp"] / 1e6 for r in rows],
            y,
            labels,
            "FRD 归一化" if key == "commands" else "状态码",
        )
    if a.tables["recovery"] and status:
        ts = next(
            (v["first_visible_integral"] for v in a.tables["recovery"] if v["first_visible_integral"]),
            None,
        )
        if ts:
            data = [v for v in status if abs(v["timestamp"] - ts) < 500000 and "eso_update_count" in v]
            a.plot(
                "recovery",
                [v["timestamp"] / 1e6 for v in data],
                [v["eso_update_count"] for v in data],
                ["累计积分"],
                "次",
                window="首次可见恢复 ±0.5 s",
            )
    for c, ch in enumerate(CHANNELS):
        replay = [x for x in a.tables["observer_replay"] if x["channel"] == ch]
        a.plot(
            "known" + str(c),
            [r["sample_us"] / 1e6 for r in replay],
            [x["known"] for x in replay],
            list("xyz"),
            "FRD rad/s²" if c else "NED m/s²",
            window="离线可复算端点",
        )
    for key, f, scale in (("pairing", "gap_us", 0.001), ("dt", "dt_s", 1000)):
        data = [
            (r["sample_us"] / 1e6, r["channel"], r[f] * scale)
            for r in a.tables["pairing_audit"]
            if r["sample_us"] and r[f] != None and np.isfinite(r[f])
        ]
        if data:
            a.plot(
                key,
                [v[0] for v in data],
                [[v if k == ch else np.nan for k in CHANNELS] for _, ch, v in data],
                list(CHANNELS),
                "ms",
                scatter=True,
            )


def svg(a, key, title):
    def label(x, y, s, size=13, fill="#193c4b"):
        return f'<text x="{x}" y="{y}" fill="{fill}" font-size="{size}">{html.escape(str(s))}</text>'

    s = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 880 348" font-family="Microsoft YaHei,sans-serif"><rect width="100%" height="100%" fill="#f7fafc"/>',
        label(24, 30, title, 19),
        label(24, 53, a.identity + " · " + a.domain),
    ]
    if key not in a.series:
        s.append(
            label(
                88,
                160,
                "无可画记录 · "
                + dict(
                    sync="缺合格对时字段",
                    age="无已证实时钟映射",
                    model="未做独立扫描",
                    voltage="缺同步电压或有效垂向扰动",
                    recovery="缺可见恢复首拍或计数",
                ).get(key, "缺同步真值" if key.startswith("truth") else "缺连续有效样本、载荷或对应字段"),
                18,
            )
        )
    else:
        x, y, labels, unit, axis, window, scatter = a.series[key]
        xmin, xmax = min(x), max(x)
        ymin, ymax = np.nanmin(y), np.nanmax(y)
        dy = ymax - ymin or 1
        dx = xmax - xmin or 1

        def xp(v):
            return 104 + 730 * (v - xmin) / dx

        def yp(v):
            return 267 - 158 * (v - ymin) / dy

        s.append(label(24, 80, unit))
        for j, name in enumerate(labels):
            s.append(label(195 + 150 * j, 80, name, 13, COLORS[j]))
        for v in np.linspace(ymin, ymax, 5 if dy and ymax != ymin else 1):
            h = yp(v)
            s.extend((f'<path stroke="#dbe6ea" d="M104 {h}H834"/>', label(9, h + 4, f"{v:.5g}")))
        for v in np.linspace(xmin, xmax, 5 if xmax != xmin else 1):
            s.append(
                label(
                    xp(v) - 24,
                    288,
                    f"{v:.6f}".rstrip("0").rstrip(".") if abs(v) < 1e6 else f"+{v-xmin:.3f}",
                )
            )
        for j in range(y.shape[1]):
            ok = np.flatnonzero(np.isfinite(y[:, j]))
            if not len(ok):
                continue
            delta = np.diff(x[ok])
            step = np.median(delta[delta > 0]) if np.any(delta > 0) else 0
            cuts = np.flatnonzero((delta <= 0) | (delta > 1.5 * step)) + 1 if not scatter else []
            for seg in np.split(ok, cuts):
                # Min/max envelope preserves isolated peaks in dense histories.
                if len(seg) > 1500:
                    seg = np.sort(
                        np.concatenate(
                            [
                                [b[np.argmin(y[b, j])], b[np.argmax(y[b, j])]]
                                for b in np.array_split(seg, 720)
                            ]
                        )
                    )
                points = [f"{xp(x[i]):.2f},{yp(y[i,j]):.2f}" for i in seg]
                path = (
                    "".join("M" + p + "h.2" for p in points)
                    if scatter or len(points) == 1
                    else "M" + "L".join(points)
                )
                s.append(
                    f'<path d="{path}" fill="none" stroke="{COLORS[j]}" stroke-width="{4 if scatter or len(points)==1 else 1.6}" stroke-linecap="round"/>'
                )
        s.append(
            label(32, 314, axis + (f" ，原点 {xmin:.6f}" if abs(xmin) >= 1e6 else "") + " · " + window)
        )
        s.append(
            label(
                32,
                336,
                "点仅表示可用记录，曲线遇长间隔断开。缺段索引见 gaps.csv，完整值见 CSV / JSON。",
                12,
            )
        )
    return "".join(s) + "</svg>"


def grid(rows, columns):
    def val(x):
        if x is None:
            return "—"
        if isinstance(x, (float, np.floating)):
            return f"{x:.6g}"
        if isinstance(x, (dict, list, np.ndarray)):
            x = text(x)
        return str(x).replace("|", "/").replace("\n", " ")

    return "\n".join(
        ["|" + "|".join(columns) + "|", "|" + "---|" * len(columns)]
        + ["|" + "|".join(val(row.get(c)) for c in columns) + "|" for row in rows]
    )


def report(a, cmd):
    verdict = a.verdict()
    save(a.out / "verdict.json", verdict)
    save(a.out / "metrics.json", a.metrics)
    save(a.out / "summary.json", a.summary)
    a.tables["evidence_coverage"] = a.checks
    for k in (
        "time_audit",
        "safety_audit",
        "pairing_audit",
        "observer_replay",
        "fault_events",
        "recovery",
        "phases",
        "gaps",
        "anomalies",
        "unmatched",
        "guard",
        "publishers",
    ):
        a.tables[k]
    for k, v in a.tables.items():
        tab(a.out / (k + ".csv"), v)
    plots(a)
    folder = a.out / "figures"
    folder.mkdir()
    s = [
        f"# M9-D4 · {a.kind} 离线审计",
        f"**{a.identity}　|　{C['version']}　|　{verdict['overall']}**",
        "实机标定 INCOMPLETE。结果限本次输入，无部署、飞行或主动控制授权。工具验证另见独立测试记录。",
        "## 结论与证据",
        grid(
            [dict(项目=k, 结果=v) for k, v in verdict.items() if k not in ("checks", "contract_sha256")],
            ["项目", "结果"],
        ),
        "## 合同检查",
        grid(
            a.checks,
            [
                "check_id",
                "description",
                "required_evidence",
                "threshold",
                "sample_count",
                "verdict",
                "reason",
            ],
        ),
        "完整阈值、覆盖率、实测值和证据索引见 verdict.json。优先级为 " + " › ".join(C["priority"]) + "。",
        "## 身份与数据来源",
        f"输入及依赖共 {len(a.files)} 个，文件和 SHA-256 见 input_inventory.json。时基为 {a.domain}。合同摘要为 "
        + PIN
        + "。",
        grid([dict(项目=k, 结果=v) for k, v in a.summary.items()], ["项目", "结果"]),
        "## 九路输入与状态",
        "源时间和时龄均用 μs。分布依次为 P50、P95、P99、最大值。缺帧为周期推断，未确认丢包。非有限及缺字段见 nonfinite.csv 和 time_audit.csv。",
        grid(
            a.tables["time_audit"],
            [
                "topic",
                "n",
                "hz",
                "age_us",
                "over",
                "future",
                "duplicate",
                "regression",
                "gap_events",
                "nonfinite",
            ],
        ),
        "## 模式、配对与已知输入",
        "发送、可见不同积分、因果复算与证明实际积分分列。输入有效不等于完成积分。原生回显允许非零。已知输入用 NED 重力及 FRD 完整惯量，积分使用前拍保持。条件差值不代表历史全路径误差。详见 pairing_audit、observer_replay、visible_compare 及 unmatched 表。",
        "## 位置及姿态 ESO",
        "位置按 NED，角速度按 FRD。创新单位分别为 m/s、rad/s，扰动为 m/s²、rad/s²。metrics.json 依次给出 xyz 和模长。PSD 仅对最长连续段做均匀重采样和 Hann 加窗。可见端点有降采样偏差。",
    ]
    if a.kind == "D3":
        s += [
            "D3 批量指标见 trials.csv，各场等效和纯外扰目标分开。总窗 [4,24) s 的 0.10 / 0.01 仅作探索。阶段与时序图限所列详例。无积分不计通过。模拟时钟不证明节点门控。",
            grid(a.tables["groups"], ["stage", "group", "ch", "n", "p50", "p95", "over"]),
        ]
    if a.kind == "D3":
        names = {
            "ideal",
            "reference",
            "lag",
            "voltage",
            "body_cgx_1",
            "input60",
            "input100",
            "loss10",
            "burst",
            "physical100",
            "A0910",
        }
        s += [
            "### 场景对照（总窗）",
            grid(
                [
                    v
                    for v in a.tables["trials"]
                    if v["name"] in names and v["stage"] in ("standard", "formal")
                ],
                [
                    "name",
                    "outcome",
                    "position_n",
                    "attitude_n",
                    "position_equivalent_total",
                    "attitude_equivalent_total",
                ],
            ),
            "### 加载与卸载",
            grid(
                [
                    v
                    for v in a.tables["response"]
                    if v.get("t10") and v["name"] in ("step0p", "step3p", "pulse")
                ],
                ["name", "channel", "t10", "rise", "settling", "overshoot", "remaining_rms"],
            ),
        ]
    if a.kind == "D0":
        s += [
            "隔离日志只含发送字段子集。first 复核首拍出现双戳且计数不变，无法直接读取 Initialized 和 dt。末次累计计数分别按发送端和订阅端记录。注入墙钟不代表节点接收。"
        ]
    if a.kind == "D2":
        s += [
            "人工与 SITL 资料分组。质量与推力标度、全惯量与力矩标度分别同比抵消。局部秩不提供绝对标度。数值与文件来源清单分开核对。"
        ]
    if a.kind == "ULog":
        s += [
            "仅按飞控发布时刻近似排序，同戳保持读取顺序。无节点状态时只复算已知输入与离线 ESO，不当作实测积分。"
        ]
    if a.kind == "T10":
        s += [
            "legacy_stale 列出旧版故障帧仍带估计的通道行号。按旧接口保留，排除无效估计。回调顺序解释只说明可能性。"
        ]
    s += [
        "### 异常索引",
        grid(a.tables["anomalies"][:8], ["row", "topic", "timestamp", "reason", "content"]),
    ]
    if a.kind == "M0":
        s += ["本机封板正式窗只读，故障 34 为位置与分配器，独立订阅和图快照不证明节点全生命周期。"]
    for ch in CHANNELS:
        m = a.metrics.get("1 全记录", {}).get(ch)
        if m:
            s += [
                f"### {ch}",
                grid(
                    [
                        dict(signal=k, mean=m[k]["mean"], std=m[k]["std"], RMS=m[k]["rms"])
                        for k in ("innovation", "disturbance")
                    ],
                    ["signal", "mean", "std", "RMS"],
                ),
            ]
    s += [
        "## 故障、复位及异常",
        f"故障状态段或复位事件 {len(a.tables['fault_events'])} 条，异常明细见 anomalies.csv、fault_events.csv、recovery.csv。复位计数包含 EKF 与 epoch，不能代表全部清空。",
        grid(
            a.tables["fault_events"][:12], ["event_id", "start_us", "flags", "causes", "reset", "reason"]
        ),
        "## 电压与动力失配",
        "质量和推力标度共同影响垂向估计。应分层检查电压、水平质心、完整惯量、动力滞后、配对延迟、有限带宽与卸载残余。相关性仅作线索，输出不等于环境力或力矩。",
        "## 分阶段覆盖",
        "以下列出前 30 个窗口，完整结果含排除原因见 phases.csv。无离地依据不推断悬停。无独立事件不从峰值推断加载。",
        grid(
            a.tables["phases"][:30],
            ["phase", "start_s", "stop_s", "position_n", "attitude_n", "basis", "excluded"],
        ),
        "## 不可判定项与补采",
        "缺口由合同表逐项列明。后续保留原始九路和状态、二进制与 P1 摘要、RMW 全生命周期、同进程双钟与选择和保持记录、带载电压电流和外扰独立真值。",
        "## 复算",
        "在项目根目录运行，输出参数替换为新目录。",
        "~~~bash\n" + cmd + "\n~~~",
        "## 图表",
    ]
    for i, (key, title) in enumerate(TITLES.items(), 1):
        path = f"figures/{i:02}_{key}.svg"
        write(a.out / path, svg(a, key, title))
        s.append(f"![{title}]({path})")
    md = "\n\n".join(s) + "\n"
    write(a.out / "report.md", md)
    page = mistune.create_markdown(escape=True, plugins=["table"])(md)
    page = re.sub('<img src="(figures/[^"]+)"[^>]*>', lambda x: (a.out / x[1]).read_text(), page)
    write(
        a.out / "report.html",
        """<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>M9-D4 离线审计</title><style>body{font:16px/1.6 "Microsoft YaHei",sans-serif;color:#143241;margin:auto;padding:3%;max-width:1100px}
h1,h2{color:#12506c;border-bottom:2px solid #23a893}th{background:#123f55;color:white}table{display:block;overflow:auto;border-collapse:collapse;font-size:14px}
td,th{padding:6px 11px;max-width:680px;overflow-wrap:anywhere}tr:nth-child(even){background:#ecf6fa}pre{white-space:pre-wrap;background:#eaf2f7;padding:14px}
svg{width:100%;break-inside:avoid}p{overflow-wrap:anywhere}</style><body>"""
        + page
        + "</body></html>",
    )
    return verdict
