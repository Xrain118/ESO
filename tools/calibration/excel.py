"""BIFF8 field dictionary. Never infer actual accuracy from the target column."""

import math
import re
from collections import Counter

import xlrd

from .common import G, check, save, sha, table, write

UNITS = {
    "kg": {"g": 0.001, "kg": 1},
    "m": {"m": 1, "mm": 0.001, "cm": 0.01, "in": 0.0254},
    "kg·m²": {"kg·m²": 1, "kg·mm²": 1e-6, "g·mm²": 1e-9, "g·cm²": 1e-7},
    "N": {"gf": G / 1000, "N": 1},
    "N·m": {"N·m": 1, "N·mm": 0.001},
    "rad/s": {"rpm": math.pi / 30, "rad/s": 1},
    "rad/s/V": {"rpm/V": math.pi / 30, "rad/s/V": 1},
    "s": {"ms": 0.001, "s": 1, "μs": 1e-6, "us": 1e-6},
    "rad": {"°": math.pi / 180, "rad": 1},
    "1": {"%": 0.01, "0 至 1": 1, "1": 1},
    "C": {"mAh": 3.6, "Ah": 3600},
    "s⁻¹": {"C": 1 / 3600},
    "count": {"个": 1, "片": 1, "S": 1, "count": 1},
    "N/unit": {"N/单位": 1},
    **{u: {u: 1} for u in ["A", "V", "W", "Hz", "m/s²", "rad/s²", "码值"]},
}
GROUP = {
    "kg": "A01",
    "m": "A02 A03 A04 A05 A06 A11b A11c B08b",
    "rad": "A07b A07c A07d B18",
    "rad/s/V": "A10b",
    "count": "A10c A11d A14b",
    "A": "A12b B13 B17",
    "C": "A14c",
    "s⁻¹": "A14d",
    "V": "A15 B12",
    "drive": "A13b A13c A13d A13e",
    "N": "B05 B06",
    "N/unit": "B07",
    "N·m": "B08a",
    "1": "B08c B11",
    "s": "B09a B09b B15",
    "Hz": "B10b",
    "m/s²": "B19",
    "rad/s²": "B20",
    "kg·m²": "B01 B02 B03 B04a B04b B04c",
    "附件名": "A16 A17 B04d B16a B16b B16c B16d",
    "文字": "A07a A21 B00a B00b B16e B21",
    "型号": "A10a A11a A12a A14a A20",
    "协议": "A13a",
    "有或无": "B10a",
}
SCALAR = {k: u for u, keys in GROUP.items() for k in keys.split()}
# (first column, field, dimension, implicit unit) for compound rows
LAYOUT = {
    "A18": (3, "motor rotor port prop spin", "motor rotor text text spin", "- - - - -"),
    "A19": (3, "x y z ax ay az", "m m m 1 1 1", "mm mm mm 1 1 1"),
    "sensor": (3, "x y z", "m m m", "mm mm mm"),
    "P": (
        2,
        "drive thrust omega current voltage power reaction",
        "1 N rad/s A V W N·m",
        "% gf rpm A V W N·m",
    ),
    "C": (3, "mass x y z dimensions shape", "kg m m m dims text", "g mm mm mm mm -"),
    "B14": (2, "charge voltage current hover start end note", "1 V A 1 s s text", "% V A 1 s s -"),
}
MULTI = {
    **{k + c: k for k in ("A18", "A19", "B14") for c in ("abcde" if k == "B14" else "abcd")},
    **{k: "sensor" for k in ("A08", "A09a", "A09b")},
    **{f"{k}{i:02}": k for k, n in [("P", 12), ("C", 18)] for i in range(1, n + 1)},
}
EXPECTED = set(SCALAR) | set(MULTI)
TEXT = {"文字", "附件名", "协议", "型号", "有或无", "text"}
POSITIVE = set(
    "A01 A02 A03 A10b A10c A11b A11c A11d A12b A14b A14c A14d A15 B01 B02 B03 B05 B06 B07 B10b B11 B12 B17".split()
)


def convert(key, field, value, dim, unit, base):
    if dim in TEXT:
        check(isinstance(value, str) and (dim == "text" or unit == dim), "类型或单位错误")
        if dim == "附件名":
            p = (base / value).resolve()
            check(p.is_relative_to(base.resolve()) and p.is_file(), "附件缺失或越界")
        return value, dim
    if dim in ("motor", "rotor"):
        v = str(value).upper().removeprefix("M" if dim == "motor" else "ROTOR").strip()
        check(re.fullmatch(r"\d(?:\.0)?", v), "编号类型错误")
        n = int(float(v))
        check(n in (range(1, 5) if dim == "motor" else range(4)), "编号越界")
        return n, "index"
    if dim == "spin":
        spin = {"顺时针": "CW", "逆时针": "CCW"}.get(value, str(value).upper())
        check(spin in ("CW", "CCW"), "旋向错误")
        return spin, "top"
    if dim == "drive":
        check(key == "A13d" or unit != "%", "端点需要脉宽或码值")
        dim = {"%": "1", "码值": "码值", "μs": "s", "us": "s", "s": "s"}.get(unit)
        check(dim, "必须指明端点单位")
    if dim == "dims" or key == "B20":
        xs = [float(x) for x in re.split(r"[×xX*，,、\s]+", str(value))]
        check(
            len(xs) in ((2, 3) if dim == "dims" else (3,))
            and all(math.isfinite(x) and x > 0 for x in xs),
            "尺寸或分轴数据非法",
        )
        dim = "m" if dim == "dims" else dim
        return [x * UNITS[dim][unit] for x in xs], dim
    check(unit in UNITS[dim], "非法单位")
    check(type(value) in (float, int) and math.isfinite(value), "需要数值单元格")
    x = value * UNITS[dim][unit]
    if key.startswith("A13"):
        check(x >= 0 and (dim != "码值" or int(x) == x), "驱动量非法")
    if dim == "count":
        check(x == int(x) and unit == {"A10c": "个", "A11d": "片", "A14b": "S"}[key], "计数类型错误")
    if key in POSITIVE or field in ("mass", "hover", "voltage"):
        check(x > 0, "必须为正")
    if dim == "1" and field not in ("ax", "ay", "az"):
        check(0 <= x <= 1, "比例越界")
    if field in ("power", "reaction", "thrust", "omega", "start", "end", "current") or key in (
        "B08a",
        "B08b",
        "B09a",
        "B09b",
        "B15",
        "B13",
    ):
        check(x >= 0, "不能为负")
    if key.startswith("A19") and field in ("x", "y"):
        sign = {"a": (1, 1), "b": (-1, -1), "c": (1, -1), "d": (-1, 1)}[key[-1]]["xy".index(field)]
        check(x * sign > 0, "FRD 象限冲突")
    return x, dim


def conflicts(rows):
    errors = []
    for f in ("motor", "rotor", "port"):
        xs = [r[f] for k, r in rows.items() if k.startswith("A18") and f in r]
        if len(set(xs)) != len(xs):
            errors.append(f"A18 重复 {f}")
    for k, r in rows.items():
        if k.startswith("A18") and "motor" in r and "rotor" in r and r["motor"] != r["rotor"] + 1:
            errors.append(k + " 电机与 Rotor 不一致")
        if k.startswith("A19") and all(t in r for t in ("ax", "ay", "az")):
            if abs(sum(r[t] ** 2 for t in ("ax", "ay", "az")) - 1) > 1e-3 or r["az"] >= 0:
                errors.append(k + " 推力轴错误")
        if k.startswith("B14") and "end" in r and "start" in r and r["end"] <= r["start"]:
            errors.append(k + " 非法窗口")
    spins = [rows.get("A18" + c, {}).get("spin") for c in "abcd"]
    if all(spins) and not (spins[0] == spins[1] != spins[2] == spins[3]):
        errors.append("A18 对角旋向异常")
    if "A13c" in rows and "A13b" in rows and rows["A13c"]["value"] <= rows["A13b"]["value"]:
        errors.append("A13 有效端点倒置")
    return errors


def read_book(path, out, evidence=None):
    digest = sha(path)
    book = xlrd.open_workbook(file_contents=path.read_bytes())
    check(book.biff_version == 80, "仅支持 BIFF8")
    sheet = book.sheet_by_name("实机标定")
    raw, header = [], []
    for i in range(sheet.nrows):
        a = sheet.row_values(i)
        k = str(a[1]).strip()
        if k == "编号":
            header = a
        elif re.fullmatch("[ABPC][0-9]{2,}[a-z]?", k):
            raw.append(
                dict(id=k, row=i + 1, cells=a, types=list(map(int, sheet.row_types(i))), header=header)
            )
    count = Counter(r["id"] for r in raw)
    errors, missing, records, rows = [], [], {}, {}
    for k in sorted(EXPECTED - set(count)):
        missing.append((k, "", "编号缺失"))
    for item in raw:
        k, a, h = item["id"], item["cells"], item["header"]
        if count[k] > 1 or k not in EXPECTED:
            errors.append(k + " 重复或未知编号")
            missing.append((k, item["row"], errors[-1]))
            continue
        if k in SCALAR:
            fields = [(3, "value", SCALAR[k], str(a[4]).strip())]
        else:
            start, names, dims, units = LAYOUT[MULTI[k]]
            fields = []
            for j, (name, dim, u) in enumerate(zip(names.split(), dims.split(), units.split()), start):
                if u not in ("1", "-"):
                    match = re.search(r"[(（](.*?)[)）]", str(h[j])) if h else None
                    u = match.group(1) if match else ""
                fields.append((j, name, dim, u))
        for j, name, dim, u in fields:
            ref = k if name == "value" else k + "." + name
            loc = f"实机标定!{chr(65 + j)}{item['row']}"
            value = a[j].strip() if isinstance(a[j], str) else a[j]
            if value == "":
                missing.append((ref, loc, "未填写"))
                continue
            meta = (evidence or {}).get(ref, {})
            source = (
                meta.get("source")
                or (a[7] if k in SCALAR or MULTI.get(k) == "sensor" else "")
                or str(path)
            )
            if dim == "drive" and "或" in u:
                matches = [x for x in ("μs", "us", "%", "码值") if x in str(a[8])]
                u = meta.get("unit") or (matches[0] if len(matches) == 1 else u)
            try:
                check(item["types"][j] in (1, 2), "日期、布尔或错误单元格")
                v, unit = convert(k, name, value, dim, u, path.parent)
                check(type(meta.get("estimated")) in (bool, type(None)), "估算标志类型错误")
                err = meta.get("error_si")
                if err is not None:
                    check(
                        (isinstance(v, list) and isinstance(err, list) and len(v) == len(err))
                        or (not isinstance(v, list) and not isinstance(err, list)),
                        "误差维度不匹配",
                    )
                    check(
                        all(
                            type(e) in (float, int) and math.isfinite(e) and e >= 0
                            for e in (err if isinstance(err, list) else [err])
                        ),
                        "误差非法",
                    )
            except (ValueError, KeyError) as e:
                errors.append(ref + " " + str(e))
                missing.append((ref, loc, str(e)))
                continue
            rows.setdefault(k, {})[name] = v
            records[ref] = dict(
                value=v,
                unit=unit,
                source=source,
                record=loc,
                estimated=meta.get("estimated"),
                error_si=meta.get("error_si"),
                note=a[8] if k in SCALAR else None,
            )
    errors.extend(conflicts(rows))
    if "A13b" in records and "A13c" in records and records["A13b"]["unit"] != records["A13c"]["unit"]:
        errors.append("A13 驱动端点单位不一致")
    check(digest == sha(path), "工作簿已变化")
    save(out / "raw.json", dict(path=str(path), sha256=digest, biff=80, rows=raw))
    save(out / "si.json", records)
    table(out / "missing.csv", ["字段", "位置", "原因"], missing)
    counts = Counter(k[0] for k in count)
    report = dict(
        ids=len(count),
        groups=dict(counts),
        values=len(records),
        missing=len(missing),
        errors=errors,
        provenance_pending=sum(
            r["estimated"] is None or r["error_si"] is None or r["source"] == str(path)
            for r in records.values()
        ),
    )
    save(out / "completeness.json", report)
    write(
        out / "completeness.md",
        f"# 实机标定导入\n\nBIFF8，{len(count)} 个编号，{dict(counts)}。有效值 {len(records)} 项，空缺或拒收 {len(missing)} 项（含可选项）。错误 {len(errors)} 项。估算标记和误差待补 {report['provenance_pending']} 项。建议精度不作为测量误差。\n\n原件 SHA-256 读取前后一致 \x60{digest}\x60。\n\n"
        + "\n".join(errors),
    )
    return rows, report
