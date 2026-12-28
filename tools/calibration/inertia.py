"""Mass properties in a common right-handed reference frame."""

from copy import deepcopy

import numpy as np

from .common import arr, check


def rotation(r):
    r = arr(r, (3, 3))
    check(
        np.allclose(r.T @ r, np.eye(3), atol=1e-8, rtol=0) and np.linalg.det(r) > 0, "要求右手正交变换"
    )
    return r


def parallel(m, d):
    return m * ((d @ d) * np.eye(3) - np.outer(d, d))


def assess(j):
    j = arr(j, (3, 3))
    check(np.array_equal(j, j.T), "惯量非对称")
    eig = np.linalg.eigvalsh(j)
    check(eig[0] > 0, "惯量非正定")
    check(eig[2] <= sum(eig[:2]) + np.spacing(eig[2]) * 4, "主惯量三角约束失败")
    diag = np.diag(np.diag(j))
    return dict(
        inertia_cg_frd_kg_m2=j.ravel(),
        principal_kg_m2=eig,
        positive=True,
        triangle_margin_kg_m2=eig[0] + eig[1] - eig[2],
        coupling=(j - diag) / np.sqrt(np.outer(j.diagonal(), j.diagonal())),
        diagonal_relative_error=np.linalg.norm(j - diag) / np.linalg.norm(j),
        angular_acceleration_error_bound=np.linalg.norm(np.linalg.solve(diag, j) - np.eye(3), 2),
    )


def cad(c):
    r = rotation(c["to_frd"])
    j = arr(c["matrix"], (3, 3))
    check(np.array_equal(j, j.T), "CAD 惯量非对称")
    check(c["convention"] in ("matrix", "products"), "必须指明惯性积约定")
    if c["convention"] == "products":
        j = 2 * np.diag(j.diagonal()) - j
    check(c["about"] in ("origin", "cg"), "未知 CAD 基准")
    if c["about"] == "origin":
        check(c["mass_kg"] > 0, "非法质量")
        j -= parallel(c["mass_kg"], arr(c["cg_from_origin_m"], (3,)))
    j = r @ j @ r.T
    return assess((j + j.T) / 2)


def intrinsic(part):
    shape = part["shape"]
    m = part["mass"]
    check(type(m) in (int, float) and np.isfinite(m) and m > 0, "非法质量")
    if shape == "point":
        return np.zeros((3, 3))
    r = rotation(part["to_frd"])
    check(shape in ("plate", "box", "cylinder"), "未知形状")
    size = arr(part["dimensions"], (3 if shape == "box" else 2,))
    check(min(size) > 0, "尺寸必须为正")
    if shape == "cylinder":
        radius, h = size
        base = (3 * radius**2 + h**2) / 12
        d = [base, base, radius**2 / 2]
    else:
        a, b, c = size if shape == "box" else (*size, 0)
        d = np.array([b * b + c * c, a * a + c * c, a * a + b * b]) / 12
    return m * r @ np.diag(d) @ r.T


def aggregate(parts):
    check(len(parts) > 0, "无部件")
    js = [intrinsic(p) for p in parts]
    m = np.array([p["mass"] for p in parts])
    pos = arr([p["position"] for p in parts], (len(parts), 3))
    cg = np.average(pos, axis=0, weights=m)
    j = sum(a + parallel(b, d) for a, b, d in zip(js, m, pos - cg))
    return m.sum(), cg, (j + j.T) / 2


def components(parts, measured=None):
    m, cg, j = aggregate(parts)
    check(measured is None or measured > 0, "整机质量非法")
    result = dict(
        component_mass_kg=m,
        centroid_from_reference_m=cg,
        mass_delta_kg=m - measured if measured else None,
        **assess(j),
        uniform_95_interval=None,
        estimated=True,
        assumptions="均匀密度，刚性安装，点质量忽略自身惯量。区间不含形状、方向及漏件系统误差。",
    )
    if all("bounds" in p for p in parts):
        rng = np.random.default_rng(911)
        samples = []
        for _ in range(1000):
            trial = deepcopy(parts)
            for p in trial:
                for k in (
                    ["mass", "position"]
                    if p["shape"] == "point"
                    else ["mass", "position", "dimensions"]
                ):
                    v = np.array(p[k])
                    err = arr(p["bounds"][k], v.shape)
                    check(np.all(err >= 0), "误差必须非负")
                    if k != "position":
                        check(np.all(v > err), "部件质量或尺寸误差范围越界")
                    val = v + rng.uniform(-err, err)
                    p[k] = val.tolist() if v.ndim else float(val)
            mass, c, t = aggregate(trial)
            samples.append(np.r_[mass, c, t.ravel()])
        result["uniform_95_interval"] = np.percentile(samples, [2.5, 97.5], axis=0)
        js = np.asarray(samples)[:, 4:].reshape(-1, 3, 3)
        eig = np.linalg.eigvalsh(js)
        result["principal_uniform_95"] = np.percentile(eig, [2.5, 97.5], axis=0)
        result["triangle_margin_uniform_95"] = np.percentile(
            eig[:, 0] + eig[:, 1] - eig[:, 2], [2.5, 97.5]
        )
        result["mass_cg_tensor_covariance"] = np.cov(samples, rowvar=False)
    return result


def workbook_tensor(rows):
    ids = "B01 B02 B03 B04a B04b B04c".split()
    if not all(k in rows for k in ids):
        return None
    a, b, c, d, e, f = (rows[k]["value"] for k in ids)
    return assess([[a, d, e], [d, b, f], [e, f, c]])
