"""Cross-run verification against published historical counts and the frozen contract."""

import sys
import xml.etree.ElementTree as ET
from .contract import C, HERE, PIN, Path, check, load, save, sha, tab, write
from .report import TITLES


def verify(folder):
    results = []

    def read(name):
        p = folder / name
        for line in (p / "SHA256SUMS.txt").read_text().splitlines():
            digest, rel = line.split("  ", 1)
            check(sha(p / rel) == digest, "摘要失败 " + rel)
        check(load(p / "manifest.json")["contract"] == PIN, "合同不符")
        if name == "tests":
            return load(p / "tests.json")
        s = load(p / "summary.json")
        v = load(p / "verdict.json")
        check(v["hardware_acceptance"] != "PASS" and v["calibration_status"] == "INCOMPLETE", "越权结论")
        check(v["overall"] != "FAIL", "存在硬失败 " + name)
        for c in v["checks"]:
            check(
                set(c) == set(C["check_fields"]) and (p / c["evidence_path"]).is_file(),
                "检查结构或索引缺失",
            )
        svg = list((p / "figures").glob("*.svg"))
        for f in svg:
            ET.parse(f)
        html = (p / "report.html").read_text()
        check(len(svg) == len(TITLES) == html.count("<svg") and "<img " not in html, "图片或 HTML 不独立")
        results.append(
            dict(
                name=name,
                sha256=sha(p / "SHA256SUMS.txt"),
                figures=len(svg),
                readonly=v["readonly_safety"],
                verdict=v["overall"],
                performance=v["observer_performance"],
            )
        )
        return s

    tests = read("tests")
    check(tests["total"] == tests["passed"] >= 50, "专项用例失败")
    l3 = read("tests/L3")
    check(
        l3["evidence"] == "L3"
        and l3["proven_integrations"] == 222
        and not l3["guard_oracle"]["difference"],
        "L3 人工",
    )
    m = read("M0")
    check(
        (m["业务回调"], m["故障34"], m["graph_checks"], m["DDS"]["n"], m["trust_losses"])
        == (90367, 9004, 719, 179, 0)
        and m["DDS"]["max_abs_us"] == [6083, 1536]
        and not m["guard_oracle"]["difference"],
        "封板差异",
    )
    trials = [read("trial" + str(i)) for i in range(1, 7)]
    totals = {
        k: sum(s[k] for s in trials)
        for k in (
            "status_sent",
            "status_received",
            "graph_checks",
            "graph_hits",
            "commands",
            "control_publishers",
            "last_count",
            "subscriber_updates",
        )
    }
    check(
        [
            totals[k]
            for k in ("status_sent", "graph_checks", "graph_hits", "commands", "control_publishers")
        ]
        == [5777, 2412, 0, 0, 0],
        "D0 差异",
    )
    check(all(len(s["first"]) == 2 and all(v["ok"] for v in s["first"]) for s in trials[3:]), "首拍差异")
    t = read("T10")
    checks = {x["check_id"]: x["verdict"] for x in load(folder / "T10/verdict.json")["checks"]}
    check(
        checks["D1"] == "NOT_APPLICABLE"
        and checks["D2"] == "PASS"
        and checks["A1"] == "INSUFFICIENT_EVIDENCE",
        "T10 旧配置与 P1 未分离",
    )
    check(
        t["trace_exact"]
        and [t[k] for k in ("compared", "position_diff", "attitude_diff", "unmatched", "order_possible")]
        == [15529, 0, 70, 550, 70],
        "T10 差异",
    )
    g = read("G5")
    check(g["d1_pairs"] == 9571 and g["d4_pairs"] == 9544, "G5 复算变化")
    d = read("D2")
    check(d["数值同一"] and d["scale_max"] < 2e-14 and d["diagonal_rms"] > 0.02, "D2 差异")
    d3 = read("D3")
    read("voltage")
    read("burst")
    empty = read("input100")
    check(empty["verified_integrations"] == 0 and empty["max_cpp_delta"] is None, "空轨迹误判")
    for name, expected in [("T10", 136236), ("D3", 9600)]:
        from .contract import csv_rows

        first = next(csv_rows(folder / name / "phases.csv"))
        check(int(first["records"]) == expected, "阶段原始记录数")
    check(
        d3["verified_integrations"] == 6684351
        and [
            d3["formal"][k]
            for k in ("planned", "complete", "invalid_inertia", "position_over", "attitude_over")
        ]
        == [1000, 999, 1, 224, 999],
        "D3 差异",
    )
    check(
        [d3["review"][k] for k in ("planned", "complete", "position_over", "attitude_over")]
        == [200, 200, 52, 200],
        "复核组差异",
    )
    save(
        folder / "verification.json",
        dict(
            contract=PIN,
            tool_verification="PASS",
            hardware_acceptance="INSUFFICIENT_EVIDENCE",
            calibration_status="INCOMPLETE",
            tests=tests,
            D0=totals,
            reports=results,
        ),
    )
    tab(folder / "index.csv", results)
    links = "".join(
        f'<tr><td><a href="{x["name"]}/report.html">{x["name"]}</a></td><td>{x["readonly"]}</td><td>{x["performance"]}</td><td>{x["verdict"]}</td></tr>'
        for x in results
    )
    write(
        folder / "index.html",
        f"""<!doctype html><html lang="zh"><meta charset="utf-8"><title>M9-D4 归档</title>
<style>body{{font:17px/1.6 sans-serif;margin:5% auto;max-width:1050px;color:#19384c}}table{{width:100%;border-collapse:collapse}}th,td{{text-align:left;padding:9px}}tr:nth-child(odd){{background:#ecf5fa}}a{{color:#016b70}}</style>
<h1>M9-D4 · 离线验收报告</h1><p>工具专项 {tests["passed"]}/{tests["total"]}。实机证据不足，标定 INCOMPLETE。无部署或控制授权。</p>
<p>正式仿真完成 999 场，平动 224 场、转动 999 场超探索预算。点击记录查阅中文报告及缺失项。</p>
<table><tr><th>记录</th><th>只读安全</th><th>观测性能</th><th>综合证据</th></tr>{links}</table>
<p><a href="tests/cases.csv">专项测试</a> · <a href="verification.json">交叉核验</a> · <a href="index.csv">报告摘要</a></p></html>""",
    )
    print(totals, tests)


if __name__ == "__main__":
    verify(Path(sys.argv[1]))
