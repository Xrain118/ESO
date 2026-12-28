"""Non-reversible motor model. Physical thrust at armed idle can be nonzero."""

from collections import defaultdict

import numpy as np

from .common import G, arr, check, plot, table


def inverse(u, a):
    u = np.asarray(u, dtype=float)
    check(0 <= a <= 1 and np.all((0 <= u) & (u <= 1)), "油门或 THR_MDL_FAC 越界")
    if a <= np.finfo("f").eps:
        return u
    if a == 1:
        return np.sqrt(u)
    return 2 * u / (1 - a + np.sqrt((1 - a) ** 2 + 4 * a * u))


def relative(x, a):
    return x * (1 - a + a * x)


def fit(points, settings, *, bootstrap=True):
    check(
        settings["source"] and settings["kind"] in ("measured", "official", "synthetic_test_only"),
        "曲线来源缺失",
    )
    check(len(points) >= 3, "至少需要三个试验点")
    for p in points:
        check({"drive", "voltage", "thrust"} <= p.keys(), "缺少动力点字段")
        for key in ("drive", "voltage", "thrust", "power", "reaction", "omega", "current"):
            if key in p and p[key] is not None:
                value = p[key]
                check(
                    not isinstance(value, (bool, np.bool_))
                    and isinstance(value, (int, float, np.number))
                    and np.isfinite(value)
                    and value >= 0,
                    "动力点非法 " + key,
                )
        if (
            settings.get("power_type") == "shaft"
            and p.get("power") is not None
            and p.get("reaction") is None
        ):
            check(p.get("omega") is not None and p["omega"] > 0 or p["power"] == 0, "轴功率需要正转速")
    check(len({p["voltage"] for p in points}) == 1, "不同电压需分组")
    data, torque = [], []
    for p in points:
        x = p["drive"]
        if settings["domain"] == "signal":
            lo, idle, hi = (settings[k] for k in ("low", "idle", "high"))
            check(lo <= idle < hi and idle <= x <= hi, "信号在怠速至有效上限之外")
            x = (x - idle) / (hi - idle)
        elif settings["domain"] == "allocator":
            x = float(inverse(x, settings["recorded_factor"]))
        else:
            check(settings["domain"] == "effective", "油门定义不明")
        f = p["thrust"]
        check(0 <= x <= 1 and f >= 0 and p["voltage"] > 0, "动力点非法")
        q = p.get("reaction")
        if q is None and (p.get("omega") or 0) > 0 and p.get("power") is not None:
            if settings.get("power_type") == "shaft":
                q = p["power"] / p["omega"]
        if q is not None:
            check(q >= 0, "输入反扭矩绝对值")
            torque.append([x, q])
        data.append([x, f])
    x, y = np.asarray(sorted(data), dtype=float).T
    check(
        np.isfinite([x, y]).all() and len(np.unique(x)) >= 3 and x[0] == 0 and x[-1] == 1,
        "需怠速、有效上限及至少一个中间点，禁止端点外推",
    )
    f0, f1 = [y[x == v].mean() for v in (0, 1)]
    check(f1 > f0, "推力端点倒置")
    z = (f1 - f0) * (x * x - x)
    residual = y - f0 - (f1 - f0) * x
    check(z @ z > np.finfo(float).tiny, "动力点退化")
    raw = z @ residual / (z @ z)
    a = float(np.clip(raw, 0, 1))
    yhat = f0 + (f1 - f0) * relative(x, a)
    err = y - yhat
    # Conditional residual bootstrap, fixed measured endpoints.
    inside = (x > 0) & (x < 1)
    interval = None
    if bootstrap and inside.sum() >= 3 and 0 <= raw <= 1:
        e = err[inside]
        noise = np.random.default_rng(901).choice(e - e.mean(), (2000, len(e)))
        interval = np.clip(np.percentile(a + noise @ z[inside] / (z @ z), [2.5, 97.5]), 0, 1)

    qcoeff, qerr = None, None
    if len({r[0] for r in torque}) >= 3:
        tx, ty = np.array(torque).T
        qcoeff = np.polynomial.polynomial.polyfit(tx, ty, 2)
        qerr = ty - np.polynomial.polynomial.polyval(tx, qcoeff)
    elif "reaction_ratio_m" in settings:
        ratio = settings["reaction_ratio_m"]
        check(ratio > 0 and settings.get("reaction_record"), "反扭矩系数无依据")
        qcoeff = ratio * np.array([f0, (f1 - f0) * (1 - a), (f1 - f0) * a])
        tx = x
    return dict(
        source=settings["source"],
        kind=settings["kind"],
        estimated=True,
        settings=settings,
        voltage=points[0]["voltage"],
        factor=a,
        unconstrained=raw,
        boundary_warning=bool(abs(raw - a) > 1e-10),
        factor_95=interval,
        idle_N=f0,
        full_N=f1,
        drive_range=[0.0, 1.0],
        rmse_N=np.sqrt(np.mean(err**2)),
        residual_N=err,
        drive=x,
        measured_N=y,
        model_N=yhat,
        q_coeff_Nm=qcoeff,
        q_range=[min(tx), max(tx)] if qcoeff is not None else None,
        q_residual_Nm=qerr,
        evidence=points,
    )


def curves(points, settings, out):
    groups = defaultdict(list)
    for p in points:
        rotor = p.get("rotor", "all")
        check(rotor == "all" or type(rotor) is int and rotor in range(4), "曲线 Rotor 编号错误")
        groups[p["voltage"], p.get("rotor", "all")].append(p)
    results = []
    for i, ((v, r), ps) in enumerate(groups.items()):
        model = dict(rotor=r, **fit(ps, settings))
        results.append(model)
        plot(
            out / f"curve{i}.svg",
            model["drive"],
            {"原始": model["measured_N"], "拟合": model["model_N"]},
            f"{v} V · 推力 (N) / 有效驱动",
        )
        table(
            out / f"curve{i}.csv",
            ["drive", "N", "fit_N", "residual_N"],
            zip(*(model[k] for k in ("drive", "measured_N", "model_N", "residual_N"))),
        )
    return results


def at(model, u, board_factor):
    x = float(inverse(u, board_factor))
    a = model["factor"]
    span = model["full_N"] - model["idle_N"]
    if board_factor <= np.finfo("f").eps:
        board_factor = 0.0
    chain = 1 - board_factor + 2 * board_factor * x
    check(chain > 0 and 0 < u < 1, "无双侧微分余量")
    f = model["idle_N"] + span * relative(x, a)
    df = span * (1 - a + 2 * a * x) / chain
    q = model["q_coeff_Nm"]
    dq = None
    if q is not None and model["q_range"][0] < x < model["q_range"][1]:
        dq = (q[1] + 2 * q[2] * x) / chain
    return f, df, dq


def symmetric(mass, h, L, df, dq):
    check(mass > 0 and 0 < h <= 1 and L > 0 and df > 0, "无效悬停参数")
    return dict(
        thrust_n_per_unit=mass * G / h,
        torque_nm_per_unit=[L * df, L * df, None if dq is None else 4 * dq],
    )


def differential(mass, h, motors, mix, models, board_factor, trim=(0, 0, 0)):
    check(mass > 0 and 0 < h < 1 and len(motors) == len(models) == 4, "需要完整四路和正悬停量")
    b = arr(mix, (4, 6))[:, [0, 1, 2, 5]].copy()
    b[:, 3] *= -1  # Column 4 is now positive collective.
    u = b @ np.r_[arr(trim, (3,)), h]
    check(min(u) > 0 and max(u) < 1, "悬停分配饱和")
    p = arr([m["pos"] for m in motors], (4, 3))
    a = arr([m["axis"] for m in motors], (4, 3))
    check(np.allclose(np.linalg.norm(a, axis=1), 1, atol=0.001) and max(a[:, 2]) < 0, "轴向错误")
    check(
        [m["rotor"] for m in motors] == list(range(4))
        and all(m["spin"] in ("CW", "CCW") for m in motors),
        "旋向或编号非法",
    )
    check(all(m["motor"] == i + 1 for i, m in enumerate(motors)), "电机与 Rotor 编号不符")
    sign = np.array([1 if m["spin"] == "CCW" else -1 for m in motors])
    f, df, dq = zip(*(at(model, x, board_factor) for model, x in zip(models, u)))
    forces = a * np.array(df)[:, None]
    moments = np.cross(p, forces)
    missing = any(x is None for x in dq)
    if not missing:
        moments -= a * (sign * dq)[:, None]
    jac = np.c_[moments, -forces[:, 2]].T @ b
    unknown = np.array([missing and np.any(a[:, i] != 0) for i in range(3)] + [False])
    flags = []
    if any(m.get("boundary_warning") for m in models):
        flags.append("拟合已触及系数边界，检查模型适用性")
    if sum(sign) != 0 or sign[0] != sign[1]:
        flags.append("旋向不是标准 X 架对角配对")
    if missing:
        flags.append("无完整反扭矩工作区间，相关行不可辨识")
    if np.ptp(u) > 1e-5 or np.ptp(df) > 1e-4 or np.ptp(np.linalg.norm(p[:, :2], axis=1)) > 1e-4:
        flags.append("非对称悬停或几何")
    if abs(-a[:, 2] @ f - mass * G) > 0.05 * mass * G:
        flags.append("该电压与指令下垂向推力偏差超过 5%，不能确认悬停工作点")
    diag = jac.diagonal()
    ratios = []
    for i, row in enumerate(jac):
        if unknown[i]:
            ratios.append(None)
            continue
        ratio = max(abs(np.delete(row, i))) / max(abs(diag[i]), 1e-12)
        ratios.append(ratio)
        if ratio > 0.05 or diag[i] <= 1e-6:
            flags.append(f"轴 {i} 交叉耦合或控制权风险")
    if np.linalg.matrix_rank(jac[~unknown]) < sum(~unknown) or np.min(np.minimum(u, 1 - u)) < 0.05:
        flags.append("秩或余量不足")
    return dict(
        thrust_n_per_unit=mass * G / h,
        torque_nm_per_unit=[None if unknown[i] else diag[i] for i in range(3)],
        jacobian=[None if unknown[i] else row for i, row in enumerate(jac)],
        cross_ratio=ratios,
        hover_error_N=-a[:, 2] @ f - mass * G,
        output=u,
        margin=np.minimum(u, 1 - u),
        warnings=flags,
        estimated=True,
        error_si=None,
        source="physical geometry + local fitted derivatives + PX4 mixer",
    )
