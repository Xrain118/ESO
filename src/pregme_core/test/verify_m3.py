#!/usr/bin/env python3
"""只读转换 M2 输入并逐标量核对 C++ 输出。禁止更新黄金数据或跳过样本。"""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import struct
import subprocess
import zipfile

import yaml


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
DATA = ROOT / "test/pregme/data"
MANIFEST = "b74f86692b962b8e38bd7cffc58b45e6c6a03e0382bf087e90d711179fe4fecb"
PROJECTION = "thrust_n thrust_e thrust_d roll pitch yaw".split()
FLAGS = ["outside_" + name for name in PROJECTION] + ["positive_down"]
EXACT = {"status", "valid", "integrated", "sample", "known", *FLAGS}


def checked(data, digest):
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f"冻结摘要不匹配，期望 {digest}")
    return data


def config(manifest):
    def load(name):
        return yaml.safe_load(checked((ROOT / name).read_bytes(), manifest["source_sha256"][name]))

    paper = load("config/paper_default.yaml")
    platform = paper["nominal_platform"]
    fixture = load("config/m2_fixture.yaml")["pregme_control"]["ros__parameters"]["fixture"]
    meta = load("config/m2_fixture_metadata.yaml")["placeholders"]["inertia_matrix"]
    if fixture["watermark"] != manifest["fixture"] or meta["status"] != "placeholder":
        raise ValueError("M2 夹具身份错误")
    values = [platform["quadcopter_mass_kg"] + platform["robotic_arm_mass_kg"]]
    values.extend(sum(meta["value"], []))
    for name, suffix in (("position", "_m"), ("attitude", "")):
        channel = paper[name]
        eso, ctrl = channel["eso"], channel["control"]
        env, gain = channel["performance_envelope"], paper["variable_gain"]
        values.extend([*eso["alpha_s_inv"], *eso["epsilon"], gain["w"], gain["d"],
                       fixture["minimum_period_s"], fixture["maximum_period_s"],
                       *env["rho_0" + suffix], *env["rho_inf" + suffix], *([env["l_s_inv"]] * 3),
                       *channel["preset_error_trajectory"]["c"], *ctrl["lambda_diagonal"],
                       *ctrl["k_diagonal"]])
    # M1 Tri 成对样本窗口，与论文夹具周期分开。
    return values + [0.001, 0.150]


def flatten(values):
    for value in values:
        if isinstance(value, (tuple, list)):
            yield from flatten(value)
        else:
            yield str(int(value) if isinstance(value, bool) else value)


def vectors(*names):
    return [n + "_" + axis for n in names for axis in "xyz"]


def eso_names(angular):
    fields = (("h_omega_frd_rad_s", "innovation_frd_rad_s", "disturbance_hat_frd_rad_s2")
              if angular else ("h_v_ned_m_s", "innovation_ned_m_s", "disturbance_hat_ned_m_s2"))
    return ["status", "valid", "integrated"] + vectors(*fields)


def eso_rows(rows, angular):
    inputs = (("angular_velocity_frd_rad_s", "known_angular_acceleration_frd_rad_s2")
              if angular else ("velocity_ned_m_s", "known_acceleration_ned_m_s2"))
    for i, row in enumerate(rows):
        stamp = 1000000 + i * 10000
        if int(row["timestamp_us"]) != stamp or float(row["time_s"]) != i * 0.01:
            raise ValueError(f"采样时间异常 {stamp}")
        row["valid"] = 1
        expected = {k: row[k] for k in eso_names(angular)}
        quantized = {"float." + k: v for k, v in expected.items()}
        # 独立检查三轴 y 和 u 的 binary32 舍入，不能由 ESO 误差容限掩盖。
        for k in vectors(*inputs):
            expected["binary32." + k] = struct.unpack("!f", struct.pack("!f", float(row[k])))[0]
        expected.update(quantized)
        yield stamp, [row[k] for k in vectors(*inputs)], expected


def loop_rows(pos, att, projections):
    inputs = vectors("position_ned_m", "velocity_ned_m_s", "desired_position_ned_m",
                     "desired_velocity_ned_m_s", "desired_acceleration_ned_m_s2")
    rotation = [f"rotation_ned_from_frd_r{i}c{j}" for i in range(3) for j in range(3)]
    p_fields = eso_names(False) + vectors(
        "rho_ned_m", "beta_ned_m", "beta_dot_ned_m_s", "beta_ddot_ned_m_s2", "tracking_error_ned_m",
        "z_ned_m", "z_dot_ned_m_s", "sliding_ned_m_s", "force_ned_n", "known_acceleration_ned_m_s2")
    q_fields = (eso_names(True) + vectors("rho", "beta", "beta_dot_s_inv", "beta_ddot_s_inv2")
                + ["q0"] + vectors("qv", "z", "z_dot_s_inv", "sliding_s_inv", "nonlinear_term_frd_rad_s2",
                                    "torque_frd_n_m", "known_angular_acceleration_frd_rad_s2"))
    for i, (p, q, tri) in enumerate(zip(pos, att, projections, strict=True)):
        stamp = p["timestamp_us"]
        if (stamp != q["timestamp_us"] or stamp != tri["timestamp_us"] or
                int(stamp) != 1000000 + 10000 * i or p["time_s"] != q["time_s"]):
            raise ValueError(f"闭环时基不一致 {stamp}")
        p["valid"] = q["valid"] = 1
        expected = {"time_s": p["time_s"]}
        expected.update({"p." + k: p[k] for k in p_fields})
        expected.update({"q." + k: q[k] for k in q_fields})
        expected.update({k: tri[k] for k in PROJECTION + vectors("force_frd_n") + FLAGS})
        yield stamp, [p[k] for k in inputs] + [q[k] for k in rotation + vectors("angular_velocity_frd_rad_s")], expected


def segment_rows(cases):
    for row in cases:
        ref, sample, values = row["reference"], row["sample"], row["values"]
        inputs = [ref[k] for k in ("timestamp_us", "position_ned_m", "velocity_ned_m_s",
                                   "acceleration_ned_m_s2", "yaw_rad", "yawspeed_rad_s")]
        inputs.extend(sample[k] for k in ("position", "velocity", "thrust_ned", "torque_frd"))
        expected = {"status": row["status"], "valid": int(values is not None)}
        if values is not None:
            expected["elapsed_s"] = values["elapsed_s"]
            for key in ("known_ned_m_s2", "native_torque_frd_nm", "h_ned_m_s", "innovation_ned_m_s",
                        "disturbance_hat_ned_m_s2", "rho_m", "beta_m", "beta_dot_m_s", "beta_ddot_m_s2",
                        "error_m", "z_m", "z_dot_m_s", "sliding_m_s", "t_vec_ned_n"):
                expected.update(zip(vectors(key), values[key], strict=True))
        yield sample["stamp"], inputs, expected


def wrench_rows(cases):
    for i, row in enumerate(cases):
        raw, known = row["candidate"], row["known"]
        inputs = [row["rotation_ned_from_frd"], row["t_vec_ned_n"], row["torque_frd_nm"]]
        fields = PROJECTION + vectors("force_frd_n") + FLAGS
        expected = dict(zip(fields, [*raw["thrust_ned"], *raw["torque_frd"], *raw["force_frd_n"],
                                     *map(int, raw["outside_unit_range"]), int(raw["positive_down"])], strict=True))
        expected["known"] = int(known is not None)
        if known:
            for key in ("acceleration_ned_m_s2", "torque_frd_nm"):
                expected.update(zip(vectors(key), known[key], strict=True))
        yield i, inputs, expected


class Replay:
    def __init__(self, binary, directory):
        self.binary, self.out = binary, directory
        m = json.loads(checked((DATA / "tri_m2_manifest.json").read_bytes(), MANIFEST))
        self.parameters = config(m)
        self.assets = m["assets_sha256"]
        self.summary = {}
        self.failures = 0
        self.tables = {}
        # 压缩包只装仓库中缺失或 NumPy 版本不同的 M2 原始 CSV，不解压到源码目录。
        with zipfile.ZipFile(HERE / "data/tri_m2_csv.zip") as z:
            for name, digest in self.assets.items():
                if name.endswith(".csv"):
                    data = z.read(name) if name in z.namelist() else (DATA / name).read_bytes()
                    self.tables[name] = list(csv.DictReader(io.StringIO(checked(data, digest).decode())))

    def compare(self, name, task, cases):
        inputs, expected = [" ".join(flatten(self.parameters))], []
        for stamp, values, results in cases:
            inputs.append(" ".join(flatten([stamp, *values])))
            expected.append({"sample": stamp, **results})
        if not expected:
            raise ValueError(f"{name} 为空")
        text = "\n".join(inputs) + "\n"
        if self.out:
            (self.out / (name + ".in")).write_text(text)
        run = subprocess.run([self.binary, task], input=text, text=True, stdout=subprocess.PIPE)
        if self.out:
            (self.out / (name + ".out")).write_text(run.stdout)
        run.check_returncode()
        stats = {}
        for i, (line, row) in enumerate(zip(run.stdout.splitlines(), expected, strict=True)):
            for token, (key, ref) in zip(line.split(), row.items(), strict=True):
                if key.startswith("binary32."):
                    ok = struct.pack("!d", float(token)) == struct.pack("!d", ref)
                    error = int(not ok)
                elif key.split(".")[-1] in EXACT:
                    ok = token == str(ref)
                    error = int(not ok)
                else:
                    actual, target = float(token), float(ref)
                    error = abs(actual - target)
                    atol, rtol = (1e-5, 1e-6) if key.startswith("float.") else (1e-12, 1e-12)
                    ok = math.isfinite(actual) and math.isfinite(target) and error <= atol + rtol * abs(target)
                field = stats.setdefault(key, dict(count=0, max_abs=-1, failures=0))
                field["count"] += 1
                if error > field["max_abs"]:
                    field.update(max_abs=error, index=i, actual=token, expected=str(ref))
                if not ok:
                    if self.failures < 12:
                        print("FAIL", name, i, key, token, ref, error)
                    field["failures"] += 1
                    self.failures += 1
        self.summary[name] = dict(rows=len(expected), fields=stats)
        for kind in ("double", "float"):
            subset = [(v["max_abs"], k) for k, v in stats.items() if k.startswith("float.") == (kind == "float")]
            if subset:
                print(name, len(expected), kind, max(subset), flush=True)

    def verify(self):
        total = 0
        for name, rows in self.tables.items():
            if "_eso_" not in name:
                continue
            angular = name.startswith("attitude")
            self.compare(name, "attitude_eso" if angular else "position_eso", eso_rows(rows, angular))
            total += len(rows)
            if angular:
                # C++ 从初始角速度自行推进式 (13)。噪声场景的合成初值在加噪前为零。
                initial = ([0.0] * 3 if "_noise_" in name else
                           [rows[0][k] for k in vectors("angular_velocity_frd_rad_s")])
                inputs = vectors("torque_frd_n_m", "true_disturbance_frd_rad_s2")
                known = vectors("known_angular_acceleration_frd_rad_s2")
                rigid = [(r["timestamp_us"], [initial if i == 0 else [], *[r[k] for k in inputs]],
                          {k: r[k] for k in known}) for i, r in enumerate(rows)]
                self.compare("rigid_" + name, "rigid", rigid)
        if total != 40216 or len(self.tables) != 21:
            raise ValueError("M2 数量不符")
        for filename, task, offset in (("position_control_v1.csv", "position", 27),
                                       ("attitude_control_v2.csv", "attitude", 48)):
            rows = self.tables[filename]
            self.compare(filename, task, [(i, list(r.values())[1:1 + offset], dict(list(r.items())[1 + offset:]))
                                         for i, r in enumerate(rows)])
        # 同时校验原入库的 NumPy 2.2.6 姿态 v2。
        raw = (DATA / "attitude_control_v2.csv").read_bytes()
        checked(raw, "e8de1f17696c5102250c0e9d5ddb701b73f6398f957f6698d9f5f5a65d9d3ef1")
        rows = list(csv.DictReader(io.StringIO(raw.decode())))
        self.compare("attitude226", "attitude", [(i, list(r.values())[1:49], dict(list(r.items())[49:]))
                                                  for i, r in enumerate(rows)])
        self.compare("closed_loop", "loop", loop_rows(
            self.tables["closed_loop_position_v1.csv"], self.tables["closed_loop_attitude_v1.csv"],
            self.tables["tri_projection_v1.csv"]))
        name = "tri_cases_v1.json"
        cases = json.loads(checked((DATA / name).read_bytes(), self.assets[name]))
        self.compare("segments", "segments", segment_rows(cases["segments"]))
        self.compare("wrenches", "wrenches", wrench_rows(cases["wrenches"]))
        if self.out:
            (self.out / "summary.json").write_text(json.dumps(self.summary, indent=2) + "\n")
        checks = sum(f["count"] for group in self.summary.values() for f in group["fields"].values())
        print("checks", checks, "failures", self.failures)
        if self.failures:
            raise SystemExit(1)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary")
    parser.add_argument("--evidence", type=Path)
    args = parser.parse_args()
    if args.evidence:
        args.evidence.mkdir(parents=True, exist_ok=False)
    Replay(args.binary, args.evidence).verify()
