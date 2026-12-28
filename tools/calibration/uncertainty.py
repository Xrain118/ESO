"""SI absolute half-widths. No inferred sensor accuracy or runtime parameters."""

from collections import Counter

import numpy as np

from . import power
from .common import G, arr, check, load, save

N = 1000
SEED = 91101
UNITS = {
    "mass_kg": "kg",
    "hover": "1",
    "pos_m": "m",
    "common_cg_m": "m",
    "thrust_N": "N",
    "reaction_Nm": "N·m",
    "power_W": "W",
    "omega_rad_s": "rad/s",
    "reaction_ratio_m": "m",
    "common_thrust_scale": "1",
    "inertia_kg_m2": "kg·m²",
}
SHAPES = {"pos_m": (4, 3), "common_cg_m": (3,), "inertia_kg_m2": (6,)}


def width(value, shape=()):
    a = arr(value, shape)
    check(np.all(a >= 0), "误差半宽不能为负")
    return a if shape else float(a)


def thrust_bounds(m, h, dm, dh):
    dm, dh = width(dm), width(dh)
    check(m > dm and h > dh and h + dh <= 1, "质量或悬停误差范围越界")
    lo, hi = G * (m - dm) / (h + dh), G * (m + dm) / (h - dh)
    nominal = m * G / h
    return dict(
        range_si=[lo, hi],
        error_si=max(nominal - lo, hi - nominal),
        standard_linearized_si=nominal * np.hypot(dm / m, dh / h) / np.sqrt(3),
        # D_T and mass are correlated because both use the same weighing.
        acceleration_per_unit_range=[G / (h + dh), G / (h - dh)],
    )


def tensor_intervals(j, widths):
    """One draw per independent entry. Never resample or clip non-physical draws."""
    rng = np.random.default_rng(SEED)
    d = width(widths, (6,))
    mats = np.broadcast_to(np.reshape(j, (3, 3)), (N, 3, 3)).copy().astype(float)
    for i, (a, b) in enumerate(((0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2))):
        mats[:, a, b] += rng.uniform(-d[i], d[i], N)
        mats[:, b, a] = mats[:, a, b]
    eig = np.linalg.eigvalsh(mats)
    invalid = (eig[:, 0] <= 0) | (eig[:, 0] + eig[:, 1] < eig[:, 2])
    return dict(
        invalid_samples=int(invalid.sum()),
        principal_95=None if invalid.any() else np.percentile(eig, [2.5, 97.5], axis=0),
    )


def _curve_plan(f, errors, si):
    settings = f["settings"]
    missing = set()
    plan = []
    q_drives = set()
    for p in f["evidence"]:
        key = p.get("record", "")
        widths = {}
        keys = {"thrust": "thrust_N"}
        if p.get("reaction") is not None:
            keys["reaction"] = "reaction_Nm"
            q_drives.add(p["drive"])
        elif (
            settings.get("power_type") == "shaft"
            and p.get("power") is not None
            and (p.get("omega") or 0) > 0
        ):
            keys.update(power="power_W", omega="omega_rad_s")
            q_drives.add(p["drive"])
        for k, name in keys.items():
            err = si.get(f"{key}.{k}", {}).get("error_si")
            if err is None:
                err = errors.get(name)
            if err is None:
                missing.add(name)
            else:
                widths[k] = width(err)
        plan.append((p, widths))
    if len(q_drives) < 3 and "reaction_ratio_m" in settings and "reaction_ratio_m" not in errors:
        missing.add("reaction_ratio_m")
    return plan, missing


def power_intervals(m, h, motors, mix, models, board, trim, errors, si):
    plans = []
    missing = {"mass_kg", "hover", "pos_m"} - errors.keys()
    for model in models:
        plan, required = _curve_plan(model, errors, si)
        missing.update(required)
        plans.append(plan)
    missing_q = missing & {"power_W", "omega_rad_s", "reaction_Nm", "reaction_ratio_m"}
    if missing - missing_q:
        return dict(missing=sorted(missing), marginal_95=None)
    rng = np.random.default_rng(SEED)
    draws = []
    rejected = Counter()
    boundary = 0
    # m and h are shared across all four motors. A shared fit is drawn only once.
    for _ in range(N):

        def noise(k):
            return rng.uniform(-errors[k], errors[k])

        try:
            mass = m + noise("mass_kg")
            hover = h + noise("hover")
            offsets = noise("pos_m")
            if "common_cg_m" in errors:
                offsets -= noise("common_cg_m")
            geom = [dict(motor, pos=motor["pos"] + offset) for motor, offset in zip(motors, offsets)]
            gain = 1 + noise("common_thrust_scale") if "common_thrust_scale" in errors else 1.0
            qbias = noise("reaction_ratio_m") if "reaction_ratio_m" in errors else 0.0
            trial = []
            for f, plan in zip(models, plans):
                ps = []
                for p, widths in plan:
                    row = p.copy()
                    for key, d in widths.items():
                        row[key] += rng.uniform(-d, d)
                    row["thrust"] *= gain
                    ps.append(row)
                settings = f["settings"].copy()
                if "reaction_ratio_m" in settings:
                    settings["reaction_ratio_m"] += qbias
                model = power.fit(ps, settings, bootstrap=False)
                if missing_q:
                    model["q_coeff_Nm"] = None
                trial.append(model)
            check(len(trial) in (1, 4), "四路动力组不完整")
            r = power.differential(
                mass, hover, geom, mix, trial * 4 if len(trial) == 1 else trial, board, trim
            )
            boundary += int(any(f["boundary_warning"] for f in trial))
            draws.append(
                [
                    r["thrust_n_per_unit"],
                    *r["torque_nm_per_unit"],
                    r["hover_error_N"],
                    min(r["margin"]),
                    *[f["factor"] for f in trial],
                ]
            )
        except ValueError as exc:
            rejected[str(exc)] += 1
    report = dict(
        missing=sorted(missing),
        rejected=dict(rejected),
        boundary_samples=boundary,
        marginal_95=None,
        columns=["D_T", "D_R", "D_P", "D_Y", "hover_error_N", "min_margin"]
        + [f"factor_{f['rotor']}" for f in models],
    )
    if rejected:
        return report
    x = np.asarray(draws, dtype=float)
    # Columns without a physical basis (typically yaw) stay null even with partial data.
    known = np.all(np.isfinite(x), axis=0)
    report["marginal_95"] = [
        np.percentile(col, [2.5, 97.5]) if ok else None for ok, col in zip(known, x.T)
    ]
    report["covariance_columns"] = [key for key, ok in zip(report["columns"], known) if ok]
    report["covariance"] = np.cov(x[:, known], rowvar=False)
    return report


def component_evidence(key, shape, si):
    """C row uncertainties only apply to the measured dimensions in that row."""

    def error(k):
        return si.get(key + "." + k, {}).get("error_si")

    measured = {"mass": error("mass"), "position": [error(k) for k in "xyz"]}
    if shape["shape"] != "point":
        measured["dimensions"] = error("dimensions")
    for name in measured:
        if name in shape and name != "dimensions":
            raise ValueError("禁止部件模型覆盖实测 " + name)
    bounds = shape.get("bounds", {})
    merged = {}
    for name, value in measured.items():
        if name in shape:
            value = None  # Explicit size reinterpretation needs its own error record.
        if value is not None and not (isinstance(value, list) and None in value):
            check(name not in bounds or np.array_equal(bounds[name], value), "部件误差冲突 " + name)
            merged[name] = value
        elif name in bounds:
            merged[name] = bounds[name]
    if merged.keys() == measured.keys():
        return dict(shape, bounds=merged)
    check(not bounds, "部件误差缺项 " + key)
    return shape


def propagate(out, model, results, m, h, motors, audit):
    si = load(out / "si.json") if (out / "si.json").exists() else {}
    source = model.get("errors", {})
    check(isinstance(source, dict) and source.keys() <= UNITS.keys(), "未知误差字段")
    errors = {k: width(v, SHAPES.get(k, ())) for k, v in source.items() if v is not None}

    def from_sheet(key, ids):
        vs = [si.get(i, {}).get("error_si") for i in ids]
        if not vs or any(v is None for v in vs):
            return
        val = np.array([width(v) for v in vs]).reshape(SHAPES.get(key, ()))
        check(key not in errors or np.array_equal(errors[key], val), "误差来源冲突 " + key)
        errors[key] = val if val.ndim else float(val)

    from_sheet("mass_kg", ["A01"])
    from_sheet("hover", ["B11"])
    from_sheet("inertia_kg_m2", ["B01", "B02", "B03", "B04a", "B04b", "B04c"])
    if motors and "motors" not in model:
        by_rotor = sorted("abcd", key=lambda c: si["A18" + c + ".rotor"]["value"])
        from_sheet("pos_m", [f"A19{c}.{k}" for c in by_rotor for k in "xyz"])
    report = dict(
        half_widths=errors,
        units=UNITS,
        seed=SEED,
        samples=N,
        assumptions="各独立量在半宽内均匀分布。共用曲线、称重、悬停指令和声明的共模误差每次仅抽一次。给定轴向、指令端点、电压、快照和 trim。区间不包括模型形式误差。",
        thrust=None,
        operating_points=[],
    )
    if m is not None and h is not None and {"mass_kg", "hover"} <= errors.keys():
        report["thrust"] = thrust_bounds(m, h, errors["mass_kg"], errors["hover"])
    if "components" in results:
        parts = model.get("parts", [])
        if not parts and "component_models" in model:
            parts = [component_evidence(k, p, si) for k, p in model["component_models"].items()]
        if (
            parts
            and all("mass" in p.get("bounds", {}) for p in parts)
            and "mass_kg" in errors
            and m is not None
        ):
            dm = sum(width(p["bounds"]["mass"]) for p in parts) + errors["mass_kg"]
            delta = results["components"]["mass_delta_kg"]
            report["mass_delta_range_kg"] = [delta - dm, delta + dm]
            report["mass_consistent_with_bounds"] = bool(abs(delta) <= dm)
    if "inertia_kg_m2" in errors:
        if results.get("workbook_inertia"):
            report["inertia"] = tensor_intervals(
                results["workbook_inertia"]["inertia_cg_frd_kg_m2"], errors["inertia_kg_m2"]
            )
        elif results.get("cad"):
            report["inertia"] = tensor_intervals(
                results["cad"]["inertia_cg_frd_kg_m2"], errors["inertia_kg_m2"]
            )
    for point in results.get("operating_points", []):
        models = sorted(
            [f for f in results["fits"] if f["voltage"] == point["voltage"]], key=lambda f: f["rotor"]
        )
        u = power_intervals(
            m,
            h,
            motors,
            audit["mix"],
            models,
            audit["factor"],
            model.get("trim", [0, 0, 0]),
            errors,
            si,
        )
        report["operating_points"].append(dict(voltage=point["voltage"], **u))
    save(out / "uncertainty.json", report)
    return report
