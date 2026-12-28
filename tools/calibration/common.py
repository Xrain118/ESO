"""Host-only files. The output tree must be new."""

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HOME = Path.home()
D0 = HOME / "ESO-m9-d0"
PX4 = HOME / "PX4-Autopilot-v1.18.0-hil"
SEAL = HOME / "px4-hil-artifacts/m9-c2-k-m0-seal-20261227-1206/raw/params-final.json"
BOOK = Path("/mnt/c/Users/LENOVO/Desktop/新建 XLS 工作表.xls")
G = 9.80665


def check(ok, msg):
    if not ok:
        raise ValueError(msg)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load(path):
    def unique(pairs):
        check(len(dict(pairs)) == len(pairs), "JSON 重复键")
        return dict(pairs)

    data = json.loads(Path(path).read_text(), object_pairs_hook=unique)
    json.dumps(data, allow_nan=False)
    return data


def save(path, data):
    with path.open("x", encoding="utf8") as f:
        json.dump(data, f, default=lambda v: v.tolist(), ensure_ascii=False, indent=2, allow_nan=False)


def write(path, s):
    with path.open("x", encoding="utf8") as f:
        f.write(s)


def table(path, keys, rows):
    with path.open("x", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for row in rows:
            w.writerow(
                [
                    "'" + x if isinstance(x, str) and x.startswith(("=", "+", "-", "@")) else x
                    for x in row
                ]
            )


def arr(v, shape):
    if isinstance(v, (tuple, list)):
        check(
            not any(isinstance(x, (bool, np.bool_)) for x in np.asarray(v, dtype=object).flat),
            "布尔量不能代替物理数值",
        )
    a = np.asarray(v)
    check(a.shape == shape and a.dtype.kind in "fiu" and np.isfinite(a).all(), f"需要有限数值 {shape}")
    return a.astype(float)


def plot(path, x, series, label):
    """Small standalone SVG, shared y axis."""
    x = np.array(x)
    y = np.concatenate(list(series.values()))

    def scale(a, bounds):
        return (a - bounds.min()) / (np.ptp(bounds) or 1)

    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 850 340">',
        '<rect width="100%" height="100%" fill="white"/>',
        '<path d="M95 38V295H820" fill="none" stroke="#789"/>',
        f'<text x="20" y="25">{label}</text>',
    ]
    for i in range(5):
        svg += [
            f'<text x="8" y="{294 - i * 62}">{y.min() + np.ptp(y) * i / 4:.4g}</text>',
            f'<text x="{90 + i * 175}" y="320">{x.min() + np.ptp(x) * i / 4:.4g}</text>',
        ]
    for i, (name, values) in enumerate(series.items()):
        c = ["#157e78", "#cc5227", "#425baf"][i]
        points = " ".join(
            f"{u:.2f},{v:.2f}"
            for u, v in zip(95 + 700 * scale(x, x), 290 - 248 * scale(np.array(values), y))
        )
        svg.append(
            f'<text x="{445 + 130 * i}" y="25" fill="{c}">{name}</text>'
            f'<polyline stroke="{c}" fill="none" stroke-width="1.6" points="{points}"/>'
        )
    write(path, "\n".join(svg) + "</svg>")
