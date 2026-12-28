"""Analysis-only provenance, deliberately outside P1 runtime YAML."""

from .common import check, load, save, sha


def collect(out, model, results, propagated):
    si = load(out / "si.json") if (out / "si.json").exists() else {}
    entries = {}

    def add(key, value, unit, where, estimated=True, error=None, source=None):
        entries[key] = dict(
            value=value,
            unit=unit,
            source=source or model.get("source") or "offline calculation",
            estimated=estimated,
            error_si=error,
            record=where,
        )

    for key, field in [("mass_kg", "A01"), ("hover", "B11")]:
        if key in model:
            add(
                key,
                model[key],
                "kg" if key == "mass_kg" else "1",
                "analysis_input.json#" + key,
                model.get("estimated"),
                model.get("errors", {}).get(key),
            )
        elif field in si:
            entries[key] = si[field]
    if "thrust_n_per_unit" in results:
        add("thrust_n_per_unit", results["thrust_n_per_unit"], "N/unit", "mass_kg,hover")
    for group in ["workbook_inertia", "cad", "components"]:
        item = results.get(group)
        if not item:
            continue
        loc = {
            "workbook_inertia": "si.json#B01,B02,B03,B04a,B04b,B04c",
            "cad": "analysis_input.json#cad",
            "components": "analysis_input.json#parts or component_models + si.json",
        }[group]
        for key, unit in [
            ("component_mass_kg", "kg"),
            ("centroid_from_reference_m", "m"),
            ("inertia_cg_frd_kg_m2", "kg·m²"),
            ("principal_kg_m2", "kg·m²"),
        ]:
            if key in item:
                add(group + "." + key, item[key], unit, loc)
        if item.get("uniform_95_interval") is not None:
            for key, i, j in [
                ("component_mass_kg", 0, 1),
                ("centroid_from_reference_m", 1, 4),
                ("inertia_cg_frd_kg_m2", 4, 13),
            ]:
                entries[group + "." + key]["uniform_95_interval_si"] = item["uniform_95_interval"][
                    :, i:j
                ]
    for i, f in enumerate(results["fits"]):
        for key, unit in [("factor", "1"), ("idle_N", "N"), ("full_N", "N"), ("q_coeff_Nm", "N·m")]:
            k = f"fits.{i}.{key}"
            add(k, f[key], unit, f"analysis.json#fits/{i}/evidence", source=f["source"])
            if key == "factor":
                entries[k]["conditional_95_interval"] = f["factor_95"]
    for i, r in enumerate(results.get("operating_points", [])):
        for key, unit in [("thrust_n_per_unit", "N/unit"), ("torque_nm_per_unit", "N·m/unit")]:
            add(
                f"operating_points.{i}.{key}",
                r[key],
                unit,
                f"analysis.json#operating_points/{i} + fits + audit.json#mix + A18/A19 or motors",
            )
    for key, entry in entries.items():
        if key.endswith("thrust_n_per_unit") and propagated["thrust"]:
            entry.update(propagated["thrust"])
        elif key in ("mass_kg", "hover") and key in propagated["half_widths"]:
            entry["error_si"] = propagated["half_widths"][key]
    for i, point in enumerate(propagated["operating_points"]):
        if point["marginal_95"] is not None:
            entries[f"operating_points.{i}.torque_nm_per_unit"]["uniform_95_by_axis"] = point[
                "marginal_95"
            ][1:4]
    save(
        out / "estimates.json",
        dict(
            kind=model.get("kind", "offline_only"),
            values=entries,
            input_sha256=sha(out / "analysis_input.json"),
            notes="null 表示未知。部件质心相对输入参考，不能直接用作 D0 几何中心偏移。",
        ),
    )


def inputs(model, rows):
    if rows:
        for key, field in [("mass_kg", "A01"), ("hover", "B11")]:
            if field in rows and key in model:
                check(rows[field]["value"] == model[key], "工作簿与分析输入冲突 " + key)
        check(
            not ("motors" in model and any(k.startswith(("A18", "A19")) for k in rows)),
            "存在两套电机数据",
        )
        check(not ("points" in model and any(k.startswith("P") for k in rows)), "存在两套动力曲线")
    check(model.get("kind") != "synthetic_test_only" or not rows, "测试数据不能与实机工作簿混用")
