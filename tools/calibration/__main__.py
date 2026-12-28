"""python3 -B -m tools.calibration --help"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

from . import (
    allocation,
    excel,
    inertia,
    logs,
    power,
    profile,
    records,
    streams,
    uncertainty,
)
from .common import BOOK, D0, ROOT, SEAL, G, check, load, save, sha, write


def simulation():
    p = profile.read(ROOT / "config/shadow_x500.yaml")
    f, s = p["fixture"], p["shadow"]
    j = [f["inertia_" + k + k + "_kg_m2"] for k in "xyz"]
    # Only the old x500 simulator explicitly assumes diagonal inertia.
    h = dict(
        mass_kg=f["body_mass_kg"],
        inertia_cg_frd_kg_m2=[j[0], 0, 0, 0, j[1], 0, 0, 0, j[2]],
        torque_nm_per_unit=s["torque_nm_per_unit"],
        thrust_n_per_unit=s["thrust_n_per_unit"],
        min_dt_us=int(f["minimum_period_s"] * 1e6),
        max_dt_us=int(f["maximum_period_s"] * 1e6),
        match_tolerance_us=s["match_tolerance_ms"] * 1000,
        input_timeout_us=s["input_timeout_ms"] * 1000,
        **s["eso"],
    )
    for channel in ("position", "attitude"):
        for k in ("alpha", "epsilon"):
            h[channel + "_" + k] = s[channel][k]
    return h, f["watermark"]


def run_log(args, out):
    p = args.log
    if args.x500:
        h, mark = simulation()
    else:
        v = profile.verify(args.profile, out, args.d0, synthetic=args.synthetic)
        check(v["calibrated"], "未标定不能复算")
        h, mark = profile.read(args.profile)["hardware"], v["watermark"]
    save(
        out / "input.json",
        dict(
            path=str(p),
            watermark=mark,
            window_us=args.window,
            sha256={str(k): sha(k) for k in (p.iterdir() if p.is_dir() else [p]) if k.is_file()},
        ),
    )
    if p.suffix == ".csv":
        with p.open(encoding="utf-8-sig") as f:
            if "topic" not in f.readline().strip().split(","):
                return logs.existing_csv(p, h, out)
    return logs.analyze(
        streams.stream(p, args.x500, args.d0),
        h,
        out,
        args.window,
        args.filter_s,
        args.motor_tau_s,
        (p.is_dir() or p.suffix in (".db3", ".mcap")) and not args.x500,
        mark,
    )


def solve(out, snapshot, model, rows=None):
    rows = rows or {}
    records.inputs(model, rows)

    def value(k):
        return rows.get(k, {}).get("value")

    result = {
        "estimated": True,
        "error_si": None,
        "frame": "NED/FRD",
        "record": "analysis_input.json + si.json (if present)",
    }
    save(out / "analysis_input.json", model)
    mass, h = model.get("mass_kg", value("A01")), model.get("hover", value("B11"))
    if mass is not None:
        check(type(mass) in (float, int) and mass > 0, "非法质量")
    if h is not None:
        check(type(h) in (float, int) and 0 < h <= 1, "非法悬停指令")
    if h is not None and mass is not None:
        check(mass > 0 and 0 < h <= 1, "质量或悬停指令错误")
        result["thrust_n_per_unit"] = mass * G / h
    result["workbook_inertia"] = inertia.workbook_tensor(rows)
    if "cad" in model:
        result["cad"] = inertia.cad(model["cad"])
    parts = model.get("parts", [])
    if rows and "component_models" in model:
        check(not parts, "不混合两个部件清单")
        si = load(out / "si.json")
        for k, shape in model["component_models"].items():
            p = rows[k]
            shape = uncertainty.component_evidence(k, shape, si)
            parts.append(
                dict(
                    mass=p["mass"],
                    position=[p[d] for d in "xyz"],
                    dimensions=p.get("dimensions"),
                    **shape,
                )
            )
    if parts:
        result["components"] = inertia.components(parts, mass)
    points = model.get("points", [dict(record=k, **v) for k, v in rows.items() if k.startswith("P")])
    fits = []
    if points and "curve" in model:
        check(
            all("drive" in p and "thrust" in p and "voltage" in p for p in points),
            "曲线各点需要驱动、推力与负载电压",
        )
        fits = power.curves(points, model["curve"], out)
    elif points:
        result["curve_missing"] = "缺少油门定义、端点或来源"
    result["fits"] = fits
    motors = model.get("motors", allocation.geometry(rows))
    audit = allocation.audit(snapshot, out, motors, fits, h)
    if motors and fits and h and mass:
        result["operating_points"] = []
        for v in sorted(set(f["voltage"] for f in fits)):
            models = {f["rotor"]: f for f in fits if f["voltage"] == v}
            check(
                set(models) == {"all"} or set(models) == set(range(4)), "需明确同型四路或每路独立曲线"
            )
            selected = [models["all"]] * 4 if "all" in models else [models[i] for i in range(4)]
            diff = power.differential(
                mass, h, motors, audit["mix"], selected, audit["factor"], model.get("trim", [0, 0, 0])
            )
            result["operating_points"].append(dict(voltage=v, **diff))
    save(out / "analysis.json", result)
    propagated = uncertainty.propagate(out, model, result, mass, h, motors, audit)
    records.collect(out, model, result, propagated)
    return result


def main():
    parser = argparse.ArgumentParser(description="M9-D1 主机离线标定。输出目录必须不存在。")
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--d0", type=Path, default=D0)
    parser.add_argument("--snapshot", type=Path, default=SEAL)
    sub = parser.add_subparsers(dest="cmd", required=True)
    for cmd in ("import", "run"):
        p = sub.add_parser(cmd)
        p.add_argument("--book", type=Path, default=BOOK)
        p.add_argument("--evidence", type=Path)
        if cmd == "run":
            p.add_argument("--model", type=Path)
    sub.add_parser("trace-t10", help="从原始 T10 归档复核时序差异")
    p = sub.add_parser("sensitivity", help="M9-D2 固定仿真及合成输入，离线重放 D0")
    p.add_argument("--trace", type=Path, default=ROOT / "output/m9-d1.1/delivery/trace")
    sub.add_parser("audit")
    sub.add_parser("test")
    p = sub.add_parser("solve")
    p.add_argument("model", type=Path)
    p.add_argument("--errors", type=Path, help="同来源 SI 误差半宽 JSON")
    p = sub.add_parser("profile")
    p.add_argument("state", choices=["INCOMPLETE", "DRAFT", "SHADOW_READY", "VALIDATED"])
    p.add_argument("--packet", type=Path)
    p = sub.add_parser("log")
    p.add_argument("log", type=Path)
    p.add_argument("--window", nargs=2, type=int, metavar=("START_US", "END_US"))
    p.add_argument("--motor-tau-s", type=float, nargs=2, metavar=("UP", "DOWN"))
    p.add_argument("--filter-s", type=float)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--x500", action="store_true")
    g.add_argument("--profile", type=Path)
    p.add_argument("--synthetic", action="store_true")
    args = parser.parse_args()
    out = args.out.resolve()
    check(
        out.is_relative_to(ROOT / "output") and out != ROOT / "output",
        "输出须位于当前研发工作区 output/ 下",
    )
    out.mkdir(parents=True, exist_ok=False)
    if args.cmd == "test":
        # Only a new nested path is passed to pytest, which clears its basetemp.
        with (out / "tests.txt").open("x") as report:
            subprocess.run(
                [
                    sys.executable,
                    "-B",
                    "-m",
                    "pytest",
                    "-q",
                    "-p",
                    "no:cacheprovider",
                    str(profile.HERE / "tests"),
                    "--basetemp",
                    str(out / "cases"),
                ],
                stdout=report,
                stderr=subprocess.STDOUT,
                env=dict(os.environ, PYTEST_DISABLE_PLUGIN_AUTOLOAD="1"),
                check=True,
            )
        print((out / "tests.txt").read_text())
    elif args.cmd == "log":
        check(not (args.synthetic and args.x500), "不得混合夹具")
        check(not args.window or args.window[0] < args.window[1], "窗口错误")
        check(args.filter_s is None or args.filter_s >= 0, "滤波时延必须非负")
        check(args.motor_tau_s is None or min(args.motor_tau_s) > 0, "时间常数必须为正")
        run_log(args, out)
    elif args.cmd == "profile":
        profile.emit(out, args.state, args.packet, args.d0)
    elif args.cmd == "trace-t10":
        from .trace import trace

        trace(out, *simulation())
    elif args.cmd == "sensitivity":
        from .sensitivity import study

        study(out, *simulation(), args.d0, args.snapshot, args.trace)
    elif args.cmd == "audit":
        allocation.audit(args.snapshot, out)
    elif args.cmd == "solve":
        model = load(args.model)
        if args.errors:
            packet = load(args.errors)
            check(
                packet.get("kind") and packet["kind"] == model.get("kind") and packet.get("source"),
                "误差来源缺失或类型不符",
            )
            check("errors" not in model, "存在两套误差记录")
            model = dict(model, errors=packet["errors"], error_source=packet["source"])
        solve(out, args.snapshot, model)
    else:
        rows, report = excel.read_book(args.book, out, load(args.evidence) if args.evidence else None)
        if args.cmd == "run":
            if report["errors"]:
                allocation.audit(args.snapshot, out)
                write(out / "blocked.txt", "先处理导入错误，已停止参数推导。")
            else:
                solve(out, args.snapshot, load(args.model) if args.model else {}, rows)
            profile.emit(out, "DRAFT" if rows and not report["errors"] else "INCOMPLETE", d0=args.d0)
    save(
        out / "manifest.json",
        {
            str(p.relative_to(out)): sha(p)
            for p in out.rglob("*")
            if p.is_file() and "oracle" not in p.relative_to(out).parts
        },
    )
    print(out)


if __name__ == "__main__":
    main()
