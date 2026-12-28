"""D2 frozen-input experiments. Rows: sample_us, init, y[3], q_wxyz[4], command[3]."""

import csv
import ctypes
import io
import os
import subprocess
import tarfile

import numpy as np

from . import streams, trace
from .common import G, arr, check, sha
from .profile import HERE
from .streams import F, Q, T, V, W

JKEY = "inertia_cg_frd_kg_m2"
CHANNELS = ("position", "attitude")
LEDGER = {
    "pairs.csv": trace.BASELINE["pairs"],
    "mismatches.csv": "fea93a0ceead9d64853029773718c2e15744405d87f3a617b025c791afa624ca",
    "dds/dds_0.db3": "b7bab418d8972fcb0b363235186bd5bdfd1acbfc32887b36c7a94f11508d4eea",
    "dds/metadata.yaml": "2bd520ec931b39254a6f7f413cab5fc44f6ac700ae4cd2c595f468e5d1aab994",
}


class Engine:
    def __init__(self, out, d0):
        core = d0 / "src/pregme_core"
        lib = out.resolve() / "sensitivity.so"
        check(not lib.exists(), "拒绝覆盖回放库")
        files = [HERE / "bridge/sensitivity.cpp", core / "src/known_input.cpp", core / "src/eso.cpp"]
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-O2",
                "-fPIC",
                "-shared",
                "-I/usr/include/eigen3",
                "-I",
                core / "include",
                *files,
                "-o",
                lib,
            ],
            env=dict(os.environ, TMPDIR=str(out.resolve())),
            check=True,
        )
        self.sources = {str(p): sha(p) for p in files + sorted((core / "include").rglob("*.hpp"))}
        buf = np.ctypeslib.ndpointer(dtype=np.float64, flags="C_CONTIGUOUS")
        self.run = ctypes.CDLL(str(lib)).replay
        self.run.argtypes = [ctypes.c_int, ctypes.c_int, buf, buf, buf]
        self.run.restype = ctypes.c_int

    def __call__(self, h, ch, rows):
        check(
            ch in CHANNELS and rows.ndim == 2 and rows.shape[1] == 12 and 0 < len(rows) < 2**31,
            "回放维数错误",
        )
        rows = np.ascontiguousarray(rows, dtype=np.float64)
        t = rows[:, 0]
        check(
            np.isfinite(rows).all()
            and np.all((t > 0) & (t < 2**53) & (t == np.floor(t)))
            and np.all(np.diff(t) > 0)
            and rows[0, 1] == 1
            and np.isin(rows[:, 1], [0, 1]).all(),
            "时间或复位非法",
        )
        check(np.max(abs(rows[:, 9:])) <= 1, "命令越界")
        if ch == "position":
            check(not rows[:, 9:11].any() and max(rows[:, 11]) <= 0, "FRD 推力错误")
        p = arr(
            [
                h["mass_kg"],
                *arr(h[JKEY], (9,)),
                h["thrust_n_per_unit"],
                *arr(h["torque_nm_per_unit"], (3,)),
                *arr(h[ch + "_alpha"], (3,)),
                *arr(h[ch + "_epsilon"], (3,)),
                h["w"],
                h["d"],
                h["min_dt_us"] / 1e6,
                h["max_dt_us"] / 1e6,
            ],
            (24,),
        )
        y = np.empty((len(rows), 9))
        ret = self.run(ch == "attitude", len(rows), p, rows, y)
        check(ret == 0 and np.isfinite(y).all(), f"D0 回放失败 {ch} 行 {ret}")
        return y


def synthetic(h):
    """Discrete rigid body, no external disturbances. Integrate held acceleration forward."""
    us = np.arange(1, 4501) * 10000
    dt = 0.01
    t = np.maximum(0, (us - 20_000_000) * 1e-6)
    extended = np.sin(np.r_[t, t[-1] + dt][:, None] * [1.2, 1.7, 2.3]) * [0.34, 0.26, 0.19]
    omega = extended[:-1]
    j = np.reshape(h[JKEY], (3, 3))
    acc = np.diff(extended, axis=0) / dt
    torque = (acc @ j.T + np.cross(omega, omega @ j.T)) / h["torque_nm_per_unit"]
    q = np.zeros((len(t), 4))
    q[0, 0] = 1
    for i, v in enumerate(omega[:-1]):
        w, r = q[i, 0], q[i, 1:]
        q[i + 1] = q[i] + 0.5 * dt * np.r_[-r @ v, w * v + np.cross(r, v)]
        q[i + 1] /= np.linalg.norm(q[i + 1])
    w, x, y, z = q.T
    down = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], axis=1)
    force = G * (1 + 0.14 * np.sin(0.87 * t))
    a = [0, 0, G] - down * force[:, None]
    vel = np.vstack([np.zeros(3), np.cumsum(a[:-1], axis=0) * dt])
    thrust = np.zeros_like(vel)
    thrust[:, 2] = -force * h["mass_kg"] / h["thrust_n_per_unit"]
    rows = {
        ch: np.c_[us, us == us[0], measurement, q, cmd]
        for ch, measurement, cmd in [("position", vel, thrust), ("attitude", omega, torque)]
    }
    return rows, {"hover": (10_000_000, 20_000_000), "excitation": (20_000_000, 45_000_001)}


def history(folder, d0):
    for name, digest in LEDGER.items():
        check(sha(folder / name) == digest, "D1.1 原始记录不符 " + name)
    check(sha(trace.ARCHIVE) == trace.INPUT_SHA, "T10 归档校验失败")
    with tarfile.open(trace.ARCHIVE) as arc:
        phases = list(csv.DictReader(io.TextIOWrapper(arc.extractfile("phases.csv"))))
    windows = {a["phase"]: (int(a["sim_us"]), int(b["sim_us"])) for a, b in zip(phases, phases[1:])}
    signals = {}
    for topic, t, _, _, r in streams.bag(folder / "dds", True, d0):
        if topic in streams.PRIMARY:
            check((topic, t) not in signals, "重复时间索引")
            signals[topic, t] = (
                [r["v" + axis] for axis in "xyz"] if topic == V else r["q" if topic == Q else "xyz"]
            )
    data = {ch: [] for ch in CHANNELS}
    expected = {ch: [] for ch in CHANNELS}
    with (folder / "pairs.csv").open(encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            ch = r["channel"]
            pos = ch == "position"
            t, u = int(r["sample_us"]), int(r["input_us"])
            q = signals[Q, int(r["q_us"])] if pos else [1, 0, 0, 0]
            data[ch].append(
                [t, int(r["init"]), *signals[V if pos else W, t], *q, *signals[F if pos else T, u]]
            )
            expected[ch].append(
                [
                    float(r[k + "_" + axis])
                    for k in ("known", "innovation", "disturbance")
                    for axis in "xyz"
                ]
            )
    data = {k: np.array(v, dtype=float) for k, v in data.items()}
    alternate = data["attitude"].copy()
    index = {int(t): i for i, t in enumerate(alternate[:, 0])}
    changed = set()
    with (folder / "mismatches.csv").open(encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            i = index[int(r["gyro_us"])]
            check(np.array_equal(alternate[i, 9:], signals[T, int(r["bag_torque_us"])]), "原始配对错误")
            alternate[i, 9:] = signals[T, int(r["status_torque_us"])]
            changed.add(i)
    check(len(changed) == 70, "时间对照组数量错误")
    return data, windows, expected, alternate
