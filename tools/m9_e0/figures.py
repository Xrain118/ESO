"""Offline, script-free SVG fallback. The report zooms the same retained vertices."""

import math
from html import escape
import numpy as np

COLORS = ("#117e78", "#c45931", "#475baf", "#965093")
WIDTH, HEIGHT = 760, 310
LEFT, RIGHT, TOP, BOTTOM = 86, 735, 64, 251


def thin(plot):
    """Keep extrema of every ordinate and explicit segment breaks."""
    t = plot["t"]
    y = plot["y"]
    finite = np.isfinite(t) & np.any(np.isfinite(y), axis=1)
    ok = np.flatnonzero(finite)
    if not len(ok):
        return []
    delta = np.diff(t[ok])
    typical = np.median(delta[delta > 0]) if np.any(delta > 0) else 0
    pieces = np.split(
        ok, 1 + np.flatnonzero((np.diff(ok) > 1) | (delta < 0) | (delta > 3 * typical))
    )
    result = []
    for ix in pieces:
        selected = {ix[0], ix[-1]}
        if len(ix) > 1800 or len(t) > 20000:
            for bucket in np.array_split(ix, min(len(ix), max(2, int(620 * len(ix) / len(t))))):
                for v in y[bucket].T:
                    if np.isfinite(v).any():
                        selected.update((bucket[np.nanargmin(v)], bucket[np.nanargmax(v)]))
            # Never bridge nonfinite components of partially populated telemetry.
            for i in np.flatnonzero(np.any(np.diff(np.isfinite(y[ix]), axis=0), axis=1)):
                selected.update((ix[i], ix[i + 1]))
            ix = np.array(sorted(selected))
        if result:
            result.append(None)
        for i in ix:
            result.append(
                [round(float(t[i]), 8)]
                + [float(f"{v:.8g}") if math.isfinite(v) else None for v in y[i]]
            )
    return result


def axis_label(k):
    return {
        "freq": "频率 / Hz",
        "space": "东 · 北 · 高 / m　等比投影",
        "xy": "东 / m",
        "ulog": "ULog 相对时间 / s",
    }.get(k, "相对时间 / s")


def points(p):
    for row in p["points"]:
        if row is None:
            yield None
        elif p["kind"] == "space":
            _, n, e, h = row
            yield [e * 0.8660254 + n * 0.5, (n * 0.8660254 - e * 0.5) * 0.5 + h * 0.8660254]
        elif p["kind"] == "xy":
            yield row[1:]
        else:
            yield row


def bounds(rows, spatial):
    xy = [r for r in rows if r is not None]
    x = [r[0] for r in xy]
    y = [v for r in xy for v in r[1:] if v is not None]
    a, b = min(x), max(x)
    c, d = min(y), max(y)
    if a == b:
        a, b = a - 0.5, b + 0.5
    if c == d:
        c, d = c - 0.5, d + 0.5
    if spatial:
        scale = 1.1 * max((b - a) / (RIGHT - LEFT), (d - c) / (BOTTOM - TOP))
        dx = (RIGHT - LEFT) * scale / 2
        dy = (BOTTOM - TOP) * scale / 2
        return (a + b) / 2 - dx, (a + b) / 2 + dx, (c + d) / 2 - dy, (c + d) / 2 + dy
    return a, b, c - 0.07 * (d - c), d + 0.07 * (d - c)


def svg(p):
    rows = list(points(p))
    spatial = p["kind"] in ("space", "xy")
    a, b, c, d = bounds(rows, spatial)
    s = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {HEIGHT}" role="img" aria-label="{escape(p["title"])}" font-family="Microsoft YaHei, sans-serif" font-size="13" fill="#536d7e"><rect width="100%" height="100%" fill="white"/>',
        f'<text x="20" y="27" fill="#123f55" font-size="17" font-weight="bold">{escape(p["title"])}</text>',
        f'<text x="20" y="49">{escape("北 / m" if p["kind"]=="xy" else p["unit"])}</text>',
    ]
    names = ["轨迹"] if spatial else p["labels"]
    for j, name in enumerate(names):
        s.append(f'<text x="{130+j*145}" y="49" fill="{COLORS[j]}">━ {escape(name)}</text>')
    s.append(f'<text x="410" y="300" text-anchor="middle">{axis_label(p["kind"])}</text>')
    s.append('<g class="axes">')
    for j in range(5):
        x = LEFT + (RIGHT - LEFT) * j / 4
        y = BOTTOM - (BOTTOM - TOP) * j / 4
        s.append(
            f'<path stroke="#dfe8ee" d="M{LEFT} {y} H{RIGHT} M{x} {TOP} V{BOTTOM}"/>'
            f'<text x="{x}" y="273" text-anchor="middle">{a+(b-a)*j/4:.4g}</text>'
            f'<text x="77" y="{y+4}" text-anchor="end">{c+(d-c)*j/4:.4g}</text>'
        )
    s.append('</g><g class="traces">')
    for j in range(1, 1 + len(names)):
        path = []
        prev = False
        for r in rows:
            if r is None or len(r) <= j or r[j] is None:
                prev = False
                continue
            x = LEFT + (RIGHT - LEFT) * (r[0] - a) / (b - a)
            y = BOTTOM - (BOTTOM - TOP) * (r[j] - c) / (d - c)
            path.append(("L" if prev else "M") + f"{x:.2f} {y:.2f}" + ("" if prev else "h.1"))
            prev = True
        s.append(
            f'<path stroke="{COLORS[j-1]}" stroke-width="1.7" fill="none" stroke-linecap="round" d="{"".join(path)}"/>'
        )
    return "".join(s) + "</g></svg>"
