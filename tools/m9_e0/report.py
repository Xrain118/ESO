"""Self-contained Simplified Chinese report with local SVG exports."""

from html import escape
from pathlib import Path
import json

from tools.calibration.common import write, save, table
from .data import digest
from .figures import thin, svg

HERE = Path(__file__).parent
COLORS = {
    "地面": "#7893a5",
    "解锁": "#56728a",
    "上锁": "#617685",
    "起飞或爬升": "#2789bd",
    "悬停": "#099678",
    "运动": "#6666b7",
    "下降或降落": "#c17c29",
    "空中": "#248993",
    "未知": "#a09ca6",
}


def text(v):
    return escape("—" if v is None else f"{v:.5g}" if isinstance(v, float) else str(v))


def grid(labels, rows):
    head = "".join(f"<th>{text(x)}</th>" for x in labels)
    body = "".join("<tr>" + "".join(f"<td>{text(x)}</td>" for x in r) + "</tr>" for r in rows)
    return (
        f"<div class='grid'><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>"
        if body
        else "<p>未提供可计算样本。</p>"
    )


def report(dest, s, q, events, plots):
    save(dest / "summary.json", s)
    save(dest / "data_quality.json", q)
    table(dest / "events.csv", ["start_s", "end_s", "kind", "detail"], events)
    table(dest / "metrics.csv", ["metric", "value", "unit", "domain"], s["metrics"])
    figures = dest / "figures"
    figures.mkdir()
    source = {
        "synthetic": "主机合成数据",
        "historical": "历史记录",
        "board": "板端记录 · 身份待复核",
        "recovery": "残缺副本",
    }.get(s["source"], "来源待核")
    duration = s["duration_s"]
    html = [
        f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>M9-E0　Mode 0 原生飞行数据报告</title><style>{(HERE/"report.css").read_text()}</style>
<body><header><div class="wrap"><small>ESO　 /　 M9-E0　 /　 MODE 0</small>　<strong>{source}</strong>
<h1>原生飞行数据报告</h1><div>{text(s['aircraft_id'])}　·　{text(s['session_id'])}</div>
<p>{text(s['domain'])}　·　{duration:.3f} s　·　{q['decoded']:,} 条 ROS 消息　·　{len(plots)} 张图</p>
<nav><a href="#time">阶段</a><a href="#quality">通信</a><a href="#plots">图表</a><a href="#detail">指标</a><a href="#evidence">证据</a></nav>
</div></header><main class="wrap">
<p class="note">本页只做离线复核，阶段为候选。主机合成样本和历史记录均不能证明本机实飞能力。未评定 G6。</p>"""
    ]
    gaps = sum(d["gaps"] for d in q["topics"].values())
    old = sum((d.get("over") or 0) + (d.get("future") or 0) for d in q["topics"].values())
    faults = q.get("faults", {})
    missing = q["missing_core"]
    readonly = q["readonly"]
    event_status = (
        "收到 " + str(q["safety_events"]) + " 帧"
        if q["safety_events"]
        else "有匹配写端，未收到事件" if q["event_publisher_seen"] else "未见匹配写端或事件"
    )
    cards = [
        (
            "通信质量",
            f"{gaps} 段间断" if q["topics"] else "缺 ROS",
            (
                f"超龄或未来戳计数 {old}，缺核心周期流 {len(missing)}"
                if q["dual_clock"]
                else "缺接收双钟，时龄未评估"
            ),
        ),
        (
            "录包完整性",
            (
                (
                    "存档待复核"
                    if q["problems"] or q["overflow"] or q["rmw_lost"] or missing
                    else "完整封存"
                )
                if q["topics"]
                else "仅 ULog"
            ),
            f"封存状态 {text(q['state'])}，溢出 {text(q['overflow'])}，RMW 报失 {text(q['rmw_lost'])}",
        ),
        (
            "飞行状态",
            f"{len(s['hover'])} 段悬停候选",
            f"预检未通过 {text(s.get('pre_flight_checks_pass'))} 帧，失效保护 {text(s.get('failsafe'))} 帧",
        ),
        (
            "软件只读",
            readonly,
            f"图检查 {text(q['graph_checks'])} 次，异常写端事件 {q['unexpected_writer']}，模式或输出异常 {text(q.get('mode_violations'))} 帧",
        ),
    ]
    html.append(
        '<div class="cards">'
        + "".join(f"<article><small>{k}</small><b>{v}</b>{u}</article>" for k, v, u in cards)
        + "</div>"
    )
    html.append(
        f"""<p>ESO 输入无效 {text(q.get('input_invalid'))} 帧，故障 34 共 {text(faults.get('34',0) if faults else None)} 帧。
故障 34 同时含位置位 2 和分配器位 32。请对照有效标志、复位计数和未达成分量，不能用通信正常推断输入有效。
安全事件流　{event_status}。图状态变化快照 {q['graph_states']} 份，其中 {q['graph_missing_eso']} 份未见唯一 ESO 节点。
模式核查覆盖请求、实际模式、输出使能、Offboard 准备和两组三轴控制量。图采样可能漏掉短命写端。</p>"""
    )
    if q["problems"]:
        html.append("<p class='note'>" + "　·　".join(map(text, q["problems"])) + "</p>")
    html.append(
        '<h2 id="time">01　阶段与异常</h2><p>选择色条区间可联动主时轴。地面、运动与悬停均需复核。粉红底纹表示故障或间断。</p>'
    )
    bands = []
    if s["phases"]:
        html.append('<div class="strip">')
        for span in s["phases"]:
            a, b, name = span["start_s"], span["end_s"], span["phase"]
            color = COLORS.get(name, "#ba415b")
            bands.append((a, b, color))
            html.append(
                f'<button style="background:{color};flex:{max(0,b-a)}" title="{name} {a:.2f}–{b:.2f} s" aria-label="{name} {a:.2f}–{b:.2f} s" data-start="{a}" data-end="{b}"></button>'
            )
        html.append('</div><div class="legend">')
        for name in dict.fromkeys(row["phase"] for row in s["phases"]):
            html.append(f'<span style="border-color:{COLORS.get(name,"#ba415b")}">{name}</span>')
        html.append("</div>")
    warnings = [
        r
        for r in events
        if r[2]
        in (
            "DDS 未建信或失信",
            "墙钟偏移跳变",
            "ESO 故障",
            "断流",
            "unexpected_writer",
            "mode_violation",
            "low_disk",
            "endpoint_warning",
            "decode_error",
        )
    ]
    # Merge overlapping warning bands instead of stacking one layer per topic.
    intervals = []
    for a, b, _, _ in warnings:
        b = max(a + 0.03, b or a)
        if intervals and intervals[-1][1] >= a:
            intervals[-1][1] = max(b, intervals[-1][1])
        else:
            intervals.append([a, b, "#cb1741"])
    bands.extend(intervals)
    html.append(
        "<details><summary>阶段索引与依据</summary>离地需新鲜解锁状态和着陆检测同时表明离地、无地面接触。悬停还需位置速度有效、低速、小倾角、低角速度和有效向上推力，连续至少 1 s。"
    )
    html.append(
        grid(
            ["开始 / s", "结束 / s", "阶段"],
            [(p["start_s"], p["end_s"], p["phase"]) for p in s["phases"][:150]],
        )
        + "</details>"
    )
    if warnings:
        html.append(
            "<h3>异常索引 · 前 12 条</h3>"
            + grid(["开始 / s", "结束 / s", "类型", "详情"], warnings[:12])
        )
    if s["hover"]:
        html.append(
            "<h3>悬停窗口</h3>"
            + grid(
                [
                    "开始 / s",
                    "结束 / s",
                    "水平漂移 / m",
                    "高度标准差 / m",
                    "向上指令 P50",
                    "指令余量",
                ],
                [
                    (
                        r["start_s"],
                        r["end_s"],
                        r["drift_m"],
                        r["altitude_std_m"],
                        r.get("up_command_p50"),
                        r.get("nominal_headroom"),
                    )
                    for r in s["hover"]
                ],
            )
        )
        html.append(
            "<p>指令余量按 1 − P95(−推力 Z) 估算，仅表示归一化上限距离。可用动力还受电压、驱动曲线、混控和饱和限制。</p>"
        )
    html.append('<h2 id="quality">02　通信与对时</h2>')
    if q["topics"]:
        rows = []
        for key, d in q["topics"].items():
            age = d.get("age_ms") or {}
            rows.append(
                (
                    key.split("/")[-1],
                    d["count"],
                    d["hz"],
                    d["jitter_ms"],
                    *(age.get(k) for k in ("p50", "p95", "p99", "max")),
                    d.get("over"),
                    d.get("future"),
                    d["duplicates"],
                    d["regressions"],
                    d["gaps"],
                    d["suspected_skips"],
                )
            )
        html.append(
            grid(
                [
                    "话题",
                    "帧数",
                    "Hz",
                    "抖动",
                    "P50",
                    "P95",
                    "P99",
                    "最大",
                    "超龄",
                    "未来",
                    "重复",
                    "回退",
                    "间断",
                    "疑缺",
                ],
                rows,
            )
        )
        html.append(
            """<p>抖动为接收间隔总体标准差。P50 至最大值为表观时龄，均以 ms 计，失信期也保留。疑缺按规划频率推算，不能当作实测丢包。
事件流可能静默。间断按相邻接收间隔统计，首尾缺流另见事件表。系统误差和调度延迟未扣除。</p>"""
        )
        if missing:
            html.append("<p>未录得核心周期流　" + "、".join(map(text, missing)) + "</p>")
        if q["missing_optional"]:
            html.append("<p>未录得辅助流　" + "、".join(map(text, q["missing_optional"])) + "</p>")
    alignment = q["alignment"]
    html.append(f"<h3>ROS 与 ULog　·　{text(alignment['status'])}</h3>")
    if alignment["segments"]:
        html.append(
            grid(
                [
                    "PX4 时间范围 / μs",
                    "锚点",
                    "漂移 / ppm",
                    "绝对误差 P95 / μs",
                    "最大 / μs",
                    "95% 残差区间 / μs",
                    "采用",
                ],
                [
                    (
                        " – ".join(map(str, r["boot_us"])),
                        r["count"],
                        r["mono"]["drift_ppm"],
                        r["mono"]["p95_error_us"],
                        r["mono"]["max_error_us"],
                        " / ".join(f"{x:.4g}" for x in r["mono"]["residual_interval_95_us"]),
                        "是" if r["accepted"] else "否",
                    )
                    for r in alignment["segments"]
                ],
            )
        )
        html.append(
            "<p>上表映射到接收单调时基，区间为拟合残差经验分位，未包含不可见链路偏差。只映射独立有效段的覆盖区间，重叠或超界留空。</p>"
        )
    if alignment.get("reason"):
        html.append("<p>" + text(alignment["reason"]) + "。保留两侧原时钟，不拼接。</p>")
    html.append(
        """<h2 id="plots">03　原生曲线</h2><p>位置和速度按 NED 北东地，机体系按 FRD 前右下，四元数顺序 wxyz。高度为 −Z，垂向速度向上为正。
推力、力矩均为归一化命令。电机指令与驱动输出不代表转速。位置无效处留白。</p>
<div class="zoom"><label>起点 <input id="t0" type="number" step="any" min="0" value="0"></label> <label>终点 <input id="t1" type="number" step="any" min="0"></label> s
<button id="apply">查看区间</button><button id="all">全程</button></div>
<p>横拖曲线选区，双击复位。拖动三维轨迹旋转。频谱和独立 ULog 图单独缩放。图形保留分桶极值，指标按全量样本计算。</p>"""
    )
    payload = []
    group = ""
    order = {"飞行状态": 0, "动力补充": 1, "只读与估计": 2, "链路与记录": 3}

    def rank(p):
        return (order.get(p["group"], 4), {"三维轨迹": 0, "水平航迹": 1}.get(p["title"], 2))

    for i, p in enumerate(sorted(plots, key=rank)):
        if group != p["group"]:
            if group:
                html.append("</div>")
            group = p["group"]
            html.append(f'<h3>{group}</h3><div class="charts">')
        item = dict(
            title=p["title"], kind=p["kind"], unit=p["unit"], labels=p["labels"], points=thin(p)
        )
        payload.append(item)
        image = svg(item)
        write(figures / f"{i+1:02}.svg", image)
        hint = {
            "space": "拖动旋转",
            "xy": "东向右，北向上",
            "freq": "频率域",
            "ulog": "独立时钟",
        }.get(item["kind"], "移动查看数值")
        html.append(
            f'<figure id="fig{i}">{image}<figcaption><output>{hint}</output><button>导出 SVG</button></figcaption></figure>'
        )
    if group:
        html.append("</div>")
    html.append('<h2 id="detail">04　指标及研究边界</h2>')
    html.append(
        f'<p><b>Mode 1　</b>{text(q["mode1"])}。本次未估计 ESO 扰动，手飞数据不能充当外扰真值，悬停统计不构成动力学标定。</p>'
    )
    html.append(grid(["指标", "结果", "单位", "来源"], s["metrics"]))
    html.append('<h2 id="evidence">05　证据与缺口</h2>')
    if "ulog" in q:
        u = q["ulog"]
        html.append(
            f'<p>ULog　{text(u["file"])}　·　损坏标志 {text(u["corrupt"])}　·　丢失段 {len(u["dropouts_ms"])}　·　DDS 对时实例 {text(u.get("timesync_instance"))}，其余流取实例 0</p>'
        )
    else:
        html.append("<p>缺 ULog，不能判断电机指令、驱动输出或 ESC 实测转速。</p>")
    for key, label in (("params", "PX4 参数快照"), ("notes", "人工记录")):
        if key in q:
            v = q[key]
            html.append(
                f'<details><summary>{label}　{text(v["file"])}</summary>SHA-256　{text(v["sha256"])}<pre>{text(v["preview"])}</pre></details>'
            )
        else:
            html.append("<p>未关联" + label + "。</p>")
    html.append(
        "<p>缺少适用量程、有效字段、足够样本或相应数据流时不绘制对应图形。传感器与角速度频谱包含机动和姿态变化，不能据此单独诊断机械故障。未给出的指标不能按零处理。</p><p>完整源索引、时钟锚点及每路计数见 data_quality.json。阶段与悬停窗口见 summary.json，事件和指标见 events.csv、metrics.csv。全程矢量图见 figures/。</p></main>"
    )
    data = json.dumps(
        dict(plots=payload, duration=duration, bands=bands),
        separators=(",", ":"),
        ensure_ascii=False,
        allow_nan=False,
    ).replace("<", "\\u003c")
    html.append(
        f'<script id="plot-data" type="application/json">{data}</script><script>{(HERE/"chart.js").read_text()}</script></body></html>'
    )
    write(dest / "index.html", "\n".join(html))
    write(
        dest / "SHA256SUMS.txt",
        "".join(
            f"{digest(path)}  {path.relative_to(dest)}\n"
            for path in sorted(dest.rglob("*"))
            if path.is_file()
        ),
    )
