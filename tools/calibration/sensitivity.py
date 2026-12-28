"""M9-D2. Conditional, frozen-input sensitivity; no hardware profile emission."""

from copy import deepcopy

import numpy as np

from . import power, profile, trace
from .common import ROOT, G, check, load, plot, save, sha, table, write
from .inertia import assess
from .profile import HERE
from .replay import CHANNELS, JKEY, LEDGER, Engine, history, synthetic

AXES = ("Jxx", "Jyy", "Jzz", "Jxy", "Jxz", "Jyz")
SINGLES = {"position": ("mass_kg", "D_T"), "attitude": (*AXES, "D_R", "D_P", "D_Y")}
JOINT = {
    "position": ("hover_h", "mass_and_D_T", "opposed_mass_D_T"),
    "attitude": ("J_all", "J_and_torque"),
}
STEPS = (-0.20, -0.10, -0.05, -0.02, -0.01, 0.01, 0.02, 0.05, 0.10, 0.20)
UNITS = {"position": ("m/s²", "m/s"), "attitude": ("rad/s²", "rad/s")}


def direction(j, key):
    i, k = ("xyz".index(a) for a in key[1:])
    delta = np.zeros_like(j, dtype=float)
    delta[i, k] = delta[k, i] = np.sqrt(j[i, i] * j[k, k])
    return delta


def vary(h, key, e):
    """e is relative except for products of inertia (normalized additive perturbation)."""
    check(np.isfinite(e) and e > -1, "非法偏差")
    v = deepcopy(h)
    j = np.reshape(h[JKEY], (3, 3))
    if key in ("mass_kg", "mass_and_D_T"):
        v["mass_kg"] *= 1 + e
    if key in ("D_T", "mass_and_D_T"):
        v["thrust_n_per_unit"] *= 1 + e
    elif key == "opposed_mass_D_T":
        v["mass_kg"] *= 1 - e
        v["thrust_n_per_unit"] *= 1 + e
    elif key == "hover_h":
        hover = h["mass_kg"] * G / h["thrust_n_per_unit"]
        check(0 < hover * (1 + e) < 1, "悬停点越界")
        v["thrust_n_per_unit"] /= 1 + e
    elif key in AXES:
        j = j + e * direction(j, key)
    elif key == "diagonal_only":
        j = np.diag(j.diagonal())
    elif key in ("J_all", "J_and_torque"):
        j = j * (1 + e)
        if key == "J_and_torque":
            v["torque_nm_per_unit"] = [d * (1 + e) for d in v["torque_nm_per_unit"]]
    elif key in ("D_R", "D_P", "D_Y"):
        v["torque_nm_per_unit"]["RPY".index(key[-1])] *= 1 + e
    else:
        check(key == "mass_kg", "未知扰动项")
    assess(j)
    v[JKEY] = j.ravel().tolist()
    return v


def jacobian(h, ch, rows, known):
    """Local known_input derivatives w.r.t. the single-factor coordinates, per unit step."""
    if ch == "position":
        a = known - [0, 0, G]
        return np.stack([-a, a], axis=2)
    j = np.reshape(h[JKEY], (3, 3))
    omega = rows[:, 2:5].astype("f").astype(float)
    torque = rows[:, 9:].astype("f").astype(float) * h["torque_nm_per_unit"]
    cols = []
    for key in AXES:
        dj = direction(j, key)
        cols.append(-known @ dj.T - np.cross(omega, omega @ dj.T))
    cols.extend(torque * axis for axis in np.eye(3))
    # Solve all columns together without constructing a numerical inverse.
    rhs = np.stack(cols, axis=2)
    return (
        np.linalg.solve(j, rhs.transpose(1, 0, 2).reshape(3, -1))
        .reshape(3, len(rows), -1)
        .transpose(1, 0, 2)
    )


def spectrum(jac):
    a = jac.reshape(-1, jac.shape[2]) / np.sqrt(len(jac))
    s = np.linalg.svd(a, compute_uv=False)
    tol = max(1e-10, 1e-9 * s[0])
    rank = int(sum(s > tol))
    return dict(
        rank=rank,
        columns=a.shape[1],
        cutoff=tol,
        singular_values=s,
        condition_nonzero=float(s[0] / s[rank - 1]) if rank else None,
    )


def metrics(delta):
    result = {}
    for name, vec in zip(("known", "innovation", "disturbance"), np.split(delta, 3, axis=1)):
        norm = np.linalg.norm(vec, axis=1)
        result.update(
            {
                name + "_rms": np.sqrt(np.mean(norm**2)),
                name + "_p95": np.percentile(norm, 95),
                name + "_max": np.max(norm),
            }
        )
        for a, avg, rms in zip("xyz", vec.mean(axis=0), np.sqrt(np.mean(vec**2, axis=0))):
            result[name + "_mean_" + a] = avg
            result[name + "_rms_" + a] = rms
    return result


def csv_records(out, name, records):
    keys = list(records[0])
    table(out / name, keys, ([r[k] for k in keys] for r in records))


def scan(engine, h, label, data, windows, expected=None, alternate=None):
    results = []
    rejected = []
    baseline = {}
    spectra = {}
    for ch, rows in data.items():
        ref = engine(h, ch, rows)
        err = np.max(abs(ref - expected[ch]), axis=0) if expected is not None else None
        check(err is None or max(err) < 1e-10, "历史回放基线不一致")
        baseline[ch] = dict(
            samples=len(rows), initializations=int(sum(rows[:, 1])), max_abs_error_by_column=err
        )
        windows_here = {"all": slice(None)}
        for name, bounds in windows.items():
            lo, hi = rows[:, 0].searchsorted(bounds)
            check(hi > lo, "空窗口 " + name)
            windows_here[name] = slice(lo, hi)
        baseline[ch]["by_window"] = {
            name: dict(n=len(rows[idx]), initializations=int(rows[idx, 1].sum()), **metrics(ref[idx]))
            for name, idx in windows_here.items()
        }
        jac = jacobian(h, ch, rows, ref[:, :3])
        spectra[ch] = {k: spectrum(jac[idx]) for k, idx in windows_here.items()}

        def record(key, e, delta):
            for name, idx in windows_here.items():
                x = delta[idx]
                results.append(
                    dict(
                        dataset=label,
                        channel=ch,
                        window=name,
                        case=key,
                        step=e,
                        n=len(x),
                        unit=UNITS[ch][0],
                        innovation_unit=UNITS[ch][1],
                        **metrics(x),
                    )
                )

        for key in (*SINGLES[ch], *JOINT[ch]):
            for e in STEPS:
                try:
                    candidate = vary(h, key, e)
                except ValueError as ex:
                    rejected.append([label, ch, key, e, str(ex)])
                    continue
                record(key, e, engine(candidate, ch, rows) - ref)
        if ch == "attitude":
            record("diagonal_only", None, engine(vary(h, "diagonal_only", 0), ch, rows) - ref)
            if alternate is not None:
                record("timing_70", None, engine(h, ch, alternate) - ref)
    return results, rejected, dict(baseline=baseline, windows_us=windows, spectra=spectra)


def ranking(records):
    # Require a physical pair; a missing side must never be interpreted as zero.
    groups = {}
    for r in records:
        if r["case"] in SINGLES[r["channel"]] and abs(r["step"]) == 0.05:
            k = tuple(r[s] for s in ("dataset", "channel", "window"))
            groups.setdefault(k, {}).setdefault(r["case"], {})[r["step"]] = r
    ranked = []
    for factors in groups.values():
        worst = [
            max(pair.values(), key=lambda r: r["disturbance_rms"])
            for pair in factors.values()
            if len(pair) == 2
        ]
        for i, r in enumerate(sorted(worst, key=lambda r: -r["disturbance_rms"]), 1):
            ranked.append(dict(rank=i, **r))
    return ranked


def grid_limits(records):
    """Two-sided finite grid, first missing or over-budget point ends the range."""
    for label in ("x500", "synthetic"):
        for ch, keys in SINGLES.items():
            for key in keys:
                vals = {
                    r["step"]: r["disturbance_rms"]
                    for r in records
                    if (r["dataset"], r["window"], r["case"]) == (label, "excitation", key)
                }
                for limit in (0.05, 0.10, 0.20) if ch == "position" else (0.005, 0.01, 0.02):
                    passed = None
                    reason = "grid_end"
                    for e in sorted(set(map(abs, STEPS))):
                        if not {-e, e} <= vals.keys():
                            reason = "physical_constraint"
                            break
                        if max(vals[-e], vals[e]) > limit:
                            reason = "budget"
                            break
                        passed = e
                    yield dict(
                        dataset=label,
                        window="excitation",
                        channel=ch,
                        case=key,
                        example_rms_budget=limit,
                        unit=UNITS[ch][0],
                        largest_tested_passing_pair=passed,
                        stop=reason,
                    )


def budget(b):
    check(0 < b < G, "静态误差预算越界")
    return dict(
        budget_m_s2=b,
        D_T_low=-b / G,
        D_T_high=b / G,
        mass_or_h_low=-b / (G + b),
        mass_or_h_high=b / (G - b),
    )


def voltage(quad, factor):
    check(quad["kind"] == "synthetic_test_only", "电压试验只允许合成夹具")
    m = quad["mass_kg"]
    L = 2 * np.linalg.norm(quad["motors"][0]["pos"])
    results = []
    for v in sorted({p["voltage"] for p in quad["points"]}, reverse=True):
        model = power.fit(
            [p for p in quad["points"] if p["voltage"] == v], quad["curve"], bootstrap=False
        )
        check(model["idle_N"] < m * G / 4 < model["full_N"], "电压条件下不能在有效区间平衡")
        x = power.inverse(
            (m * G / 4 - model["idle_N"]) / (model["full_N"] - model["idle_N"]), model["factor"]
        )
        h = float(power.relative(x, factor if factor > np.finfo("f").eps else 0))
        if not results:
            h0 = h
        f0 = power.at(model, h0, factor)[0]
        f, df, dq = power.at(model, h, factor)
        check(abs(f * 4 - m * G) < 1e-9, "平衡残差超限")
        d = power.symmetric(m, h, L, df, dq)
        results.append(
            dict(
                voltage_V=v,
                board_factor=factor,
                curve_factor=model["factor"],
                hover=h,
                fixed_h0_force_minus_weight_N=4 * f0 - m * G,
                equilibrium_stale_D_T_bias_down_m_s2=G * (h / h0 - 1),
                D_T=d["thrust_n_per_unit"],
                D_R=d["torque_nm_per_unit"][0],
                D_P=d["torque_nm_per_unit"][1],
                D_Y=d["torque_nm_per_unit"][2],
            )
        )
    return results


def offset(h):
    j = np.reshape(h[JKEY], (3, 3))
    for i, axis in enumerate("xy"):
        for mm in (1, 2, 5):
            arm = -np.eye(3)[i] * mm * 0.001
            tau = np.cross(arm, [0, 0, -h["mass_kg"] * G])
            yield dict(
                cg_axis=axis,
                offset_mm=mm,
                moment_Nm=np.linalg.norm(tau),
                **dict(zip(("roll_rad_s2", "pitch_rad_s2", "yaw_rad_s2"), np.linalg.solve(j, tau))),
            )


def summary(out, records, ranks, results):
    lines = [
        "# M9-D2 离线敏感性",
        "",
        "仅适用于冻结输入的 T10 仿真和人工夹具。无实机校准或验收结论。",
        "",
        "## 双向 5% 偏差的影响",
        "",
        "每项取正负两侧中扰动增量向量 RMS 较大的一侧。非对角项以两对应主对角元素的几何均值为基准。"
        "各窗口沿用整段历史，按样本等权统计。平动用 m/s²，转动用 rad/s²。",
        "",
        "|数据|窗口|通道|前 3 项及扰动增量 RMS|已知输入局部秩|",
        "|---|---|---|---|---|",
    ]
    for label, info in results.items():
        for window in ["hover", "excitation", "all"]:
            for ch in CHANNELS:
                group = [
                    r for r in ranks if (r["dataset"], r["window"], r["channel"]) == (label, window, ch)
                ]
                s = info["spectra"][ch][window]
                top = (
                    "、".join(f"{r['case']} {r['disturbance_rms']:.5g}" for r in group[:3])
                    if s["rank"]
                    else "无激励"
                )
                lines.append(f"|{label}|{window}|{ch}|{top}|{s['rank']}/{s['columns']}|")
        for ch, names in [
            ("position", ["mass_kg", "D_T", "mass_and_D_T"]),
            ("attitude", ["D_R", "D_P", "D_Y"]),
        ]:
            series = {}
            for key in names:
                by_step = {
                    r["step"]: r["disturbance_rms"]
                    for r in records
                    if (r["dataset"], r["window"], r["case"]) == (label, "excitation", key)
                }
                series[key] = [by_step[e] if e else 0 for e in sorted((*STEPS, 0))]
            plot(
                out / f"{label}_{ch}.svg",
                sorted([0] + [100 * s for s in STEPS]),
                series,
                f"{label} 激励段 · 横轴偏差 % · Δ扰动 RMS ({UNITS[ch][0]})",
            )
    lines += [
        "",
        "## 证据范围",
        "",
        "局部秩来自 known_input 的解析导数，未计入外扰未知量和传感器误差。"
        "同源缩放、对角化与时间替换仅列在全量表，未混入单项排名。"
        "物理约束不通过的点见 rejected.csv。全段含地面复位及施加外扰的时段，优先查看激励段。",
        "",
        "静态和动态预算表仅演示如何反推测量精度。动态表按双向均通过的连续试验点统计，空白表示第一档已未通过。"
        "所有示例预算均未用于实机验收。",
        "",
        "## 70 条配对差异的独立对照",
        "",
        "仅按历史状态替换 70 个角速度样本关联的力矩，保留原有复位点。下表单位为 rad/s²。",
        "",
        "|窗口|已知输入增量 RMS|扰动增量 RMS|扰动增量峰值|",
        "|---|---|---|---|",
        *[
            f"|{r['window']}|{r['known_rms']:.6g}|{r['disturbance_rms']:.6g}|{r['disturbance_max']:.6g}|"
            for r in records
            if r["case"] == "timing_70" and r["window"] in ("hover", "excitation", "all")
        ],
        "",
        "## 激励段偏差曲线",
        "",
    ]
    for label in results:
        for ch in CHANNELS:
            lines.append(f"![{label} {ch}]({label}_{ch}.svg)")
    write(out / "report.md", "\n".join(lines) + "\n")


def study(out, h, mark, d0, snapshot, folder):
    sy_file = HERE / "fixtures/test_only.json"
    quad_file = HERE / "fixtures/quad.json"
    config = ROOT / "config/shadow_x500.yaml"
    check(
        sha(config) == "95a3e8a6446f086343196bd460f5bb73c78d32d4ba2ff7465ebedc4f5f94f1e4",
        "仿真配置已变化",
    )
    check(
        sha(quad_file) == "f9de0b9985d215311a9e4394fcd4582ed7fc630288176a9d9a1f91ba8c71368b",
        "动力夹具已变化",
    )
    sy = load(sy_file)
    digest = profile.digest(sy, d0)
    check(
        digest == "47dc5cc52777d20ef7cba6ff1ccc5f23427c8a1e3d63a47ba3b7a2dc21f97e0c", "合成夹具摘要错误"
    )
    profile.typed(dict(sy, parameter_set_sha256=digest), d0)
    engine = Engine(out, d0)
    sources = engine.sources | {
        str(p): sha(p)
        for p in [
            config,
            sy_file,
            quad_file,
            snapshot,
            trace.ARCHIVE,
            *sorted(HERE.glob("*.py")),
            d0 / "tools/profile_hash.py",
        ]
    }
    sources.update({str(folder / k): v for k, v in LEDGER.items()})
    records = []
    rejected = []
    results = {}
    for label, model, inputs in [("synthetic", sy, synthetic(sy)), ("x500", h, history(folder, d0))]:
        rows, bad, info = scan(engine, model, label, *inputs)
        records.extend(rows)
        rejected.extend(bad)
        results[label] = info
    for r in records:
        if r["case"] in ("J_and_torque", "mass_and_D_T"):
            check(
                max(r[k + "_max"] for k in ("known", "innovation", "disturbance")) < 1e-10,
                "同尺度不变性失败",
            )
    ranks = ranking(records)
    csv_records(out, "sweep.csv", records)
    csv_records(out, "ranking_5pct.csv", ranks)
    table(out / "rejected.csv", ["dataset", "channel", "case", "step", "reason"], rejected)
    csv_records(out, "example_grid.csv", list(grid_limits(records)))
    csv_records(out, "static_budget.csv", [budget(b) for b in (0.05, 0.1, 0.2)])
    csv_records(
        out,
        "synthetic_voltage.csv",
        voltage(load(quad_file), float(load(snapshot)["table"]["THR_MDL_FAC"])),
    )
    csv_records(out, "synthetic_cg.csv", list(offset(sy)))
    save(
        out / "study.json",
        dict(
            scope="offline_simulation_and_synthetic_only",
            hardware_digest=None,
            synthetic_fixture_digest=digest,
            x500_watermark=mark,
            sources_sha256=sources,
            steps=STEPS,
            jacobian_columns=SINGLES,
            datasets=results,
            rejected=len(rejected),
        ),
    )
    summary(out, records, ranks, results)
