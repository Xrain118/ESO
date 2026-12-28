"""P1 stays D0-owned. Read its template and digest and verify with its C++ reader."""

import importlib.util
import subprocess
from pathlib import Path

import numpy as np
import yaml

from .common import D0, G, arr, check, load, save, sha, write
from .inertia import assess

HERE = Path(__file__).parent
UNITS = dict(
    mass_kg="kg",
    diagonal_m="m",
    cg_frd_m="m",
    inertia_cg_frd_kg_m2="kg·m²",
    thrust_n_per_unit="N/unit",
    torque_nm_per_unit="N·m/unit",
    position_alpha="s⁻¹",
    position_epsilon="1",
    attitude_alpha="s⁻¹",
    attitude_epsilon="1",
    w="1",
    d="1",
    match_tolerance_us="μs",
    input_timeout_us="μs",
    min_dt_us="μs",
    max_dt_us="μs",
)


def digest(h, d0=D0):
    spec = importlib.util.spec_from_file_location("d0_hash", d0 / "tools/profile_hash.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.hardware_digest(h)


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        check(len(result) == len(node.value), "YAML 重复键")
        return result


def read(path):
    return yaml.load(path.read_text(), Loader=UniqueLoader)["pregme_control"]["ros__parameters"]


def typed(h, d0=D0):
    template = read(d0 / "config/px4_v118_shadow.yaml")["hardware"]
    check(h.keys() == template.keys(), "P1 键不匹配")
    for k, default in template.items():
        v = h[k]
        check(type(v) is type(default), k + " 类型错误")
        if isinstance(v, list):
            check(len(v) == len(default) and all(type(x) is float for x in v), k + " 数组错误")
        if k in UNITS:
            check(np.all(np.isfinite(v)), k + " 非有限")
    check(h["schema"] == 1, "P1 schema 不符")
    assess(np.reshape(h["inertia_cg_frd_kg_m2"], (3, 3)))
    for k in (
        "mass_kg",
        "diagonal_m",
        "thrust_n_per_unit",
        "torque_nm_per_unit",
        "w",
        "position_alpha",
        "attitude_alpha",
    ):
        check(np.min(h[k]) > 0, k + " 必须为正")
    for k in ("position_epsilon", "attitude_epsilon"):
        check(0 < min(h[k]) <= max(h[k]) < 1, k + " 越界")
    check(
        h["d"] >= 0
        and 0 < h["match_tolerance_us"] <= h["input_timeout_us"] <= 200000
        and 0 < h["min_dt_us"] < h["max_dt_us"] <= h["input_timeout_us"],
        "增益或时限非法",
    )
    check(all(h[k].strip() and h[k] != "unset" for k in ["accuracy", "source", "version"]), "来源缺失")


def rotation(q):
    q = arr(q, (4,))
    check(0.81 <= q @ q <= 1.21, "无效四元数")
    w, x, y, z = q / np.linalg.norm(q)
    a = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + 2 * w * a + 2 * a @ a


def position(h, q, f):
    return np.array([0.0, 0.0, G]) + rotation(q) @ np.array(f) * h["thrust_n_per_unit"] / h["mass_kg"]


def attitude(h, w, t):
    j = np.reshape(h["inertia_cg_frd_kg_m2"], (3, 3))
    return np.linalg.solve(j, np.multiply(t, h["torque_nm_per_unit"]) - np.cross(w, j @ w))


def verify(path, out, d0=D0, synthetic=False, exe=None):
    params = read(path)
    h = params["hardware"]
    check(
        set(params) == {"mode", "enable_control_output", "use_sim_time", "hardware"}
        and params["mode"] == 0
        and params["enable_control_output"] is False
        and params["use_sim_time"] is False,
        "必须保持 Mode 0 且关闭输出和仿真",
    )
    if exe is None:
        build = out / "oracle"
        subprocess.run(["bash", HERE / "bridge/build.sh", d0, build], check=True)
        exe = build / "build/probe"
    sandbox = out / "isolated"
    subprocess.run(
        [
            "bash",
            d0 / "tools/m9/d0_isolate.sh",
            "118",
            sandbox,
            exe.resolve(),
            "synthetic_test_only" if synthetic else "hardware",
            "--ros-args",
            "--params-file",
            path.resolve(),
        ],
        check=True,
    )
    data = load(sandbox / "readback.json")
    check(
        data["identity"] == h["identity"] and data["digest"] == h["parameter_set_sha256"],
        "C++ 读回不符",
    )
    check(data["watermark"] == ":".join([h["identity"], h["version"], data["digest"][:12]]), "水印不符")
    if data["calibrated"]:
        typed(h, d0)
        check(data["digest"] == digest(h, d0), "D0 摘要不符")

        def f32(v):
            return np.asarray(v, dtype="f").astype(float)

        reference = [
            position(h, f32([0.8, 0.2, 0.4, -0.4]), f32([0, 0, -0.42])),
            attitude(h, f32([0.3, -0.4, 0.5]), f32([0.02, -0.03, 0.04])),
        ]
        actual = np.array([data["position"], data["attitude"]])
        data["known_input_max_error"] = np.max(abs(actual - reference))
        check(np.allclose(actual, reference, atol=1e-10, rtol=1e-10), "known_input 交叉验证失败")
    else:
        check(params == read(d0 / "config/px4_v118_shadow.yaml"), "不完整模板")
    save(out / "validation.json", data)
    return data


def emit(out, state, packet=None, d0=D0, exe=None):
    """No path from test data or offline estimates to a measured profile."""
    template = d0 / "config/px4_v118_shadow.yaml"
    check(state in ("INCOMPLETE", "DRAFT", "SHADOW_READY", "VALIDATED"), "状态错误")
    if state in ("INCOMPLETE", "DRAFT"):
        check(packet is None, "不向模板合并部分参数")
        save(
            out / "required.json",
            {
                k: dict(
                    unit=u,
                    value=None,
                    source=None,
                    record=None,
                    estimated=None,
                    error=None,
                    file=None,
                    sha256=None,
                )
                for k, u in UNITS.items()
            },
        )
        path = out / "unverified.yaml"
        write(path, template.read_text())
        sources = dict(template=str(template), sha256=sha(template), reason="未标定，占位符不是实测")
    else:
        check(packet is not None, "缺测量证据包")
        doc = yaml.safe_load(template.read_text())
        pack = load(packet)
        h, sources = pack["hardware"], pack["sources"]
        check(set(UNITS) <= sources.keys(), "缺 P1 数值来源")
        check(
            pack["kind"] == "measurement"
            and h["identity"] == "measured_frd"
            and h["source"].startswith("measurement:")
            and h["source"][12:].strip(),
            "拒绝非测量身份",
        )
        check(
            not any(s in str(pack).lower() for s in ("synthetic", "x500", "合成", "仿真")),
            "测试数据禁止进入实机配置",
        )
        check("parameter_set_sha256" not in h, "提交未签摘要的 P1 硬件表")
        h["parameter_set_sha256"] = digest(h, d0)
        typed(h, d0)
        for k, u in UNITS.items():
            r = sources[k]
            check(
                r["unit"] == u
                and r["estimated"] is False
                and r["source"].strip()
                and r["record"].strip()
                and r["value"] == h[k],
                "来源或数值不匹配 " + k,
            )
            check(np.all(arr(r["error"], np.shape(h[k])) >= 0), "误差非法")
            evidence = (packet.parent / r["file"]).resolve()
            check(
                evidence.is_relative_to(packet.parent.resolve())
                and evidence.is_file()
                and sha(evidence) == r["sha256"],
                "原始文件缺失或变化",
            )
        if state == "VALIDATED":
            approval = pack["validation"]
            check(
                approval["reviewer"].strip()
                and approval["digest"] == h["parameter_set_sha256"]
                and approval["software_pass"] is True,
                "缺对应摘要的软件复核记录",
            )
        doc["pregme_control"]["ros__parameters"]["hardware"] = h
        path = out / "review-input.yaml"
        write(path, yaml.safe_dump(doc, allow_unicode=True, sort_keys=False))
    result = verify(path, out, d0, exe=exe)
    if state in ("SHADOW_READY", "VALIDATED"):
        check(result["calibrated"] and result["identity"] == "measured_frd", "实测身份读取失败")
        path = out / "candidate.yaml"
        write(path, (out / "review-input.yaml").read_text())
    save(out / "sources.json", sources)
    save(
        out / "state.json",
        dict(
            state=state,
            sha256=sha(path),
            watermark=result["watermark"],
            hardware_digest=result["digest"],
            flight_acceptance=False,
        ),
    )
    return result
