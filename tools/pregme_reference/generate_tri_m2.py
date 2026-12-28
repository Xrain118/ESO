#!/usr/bin/env python3
"""按 M2 顺序重建公式向量、Tri 边界、闭环诊断和图形。仅接受新目录。"""

import argparse
import csv
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    __package__ = "tools.pregme_reference"

import numpy as np

from . import generate_attitude_golden_vectors as angular
from . import generate_golden_vectors as linear
from . import plot_reproduction as plots
from .equations import load_paper_default, paper_default_sha256
from .generate_closed_loop_vectors import write_closed_loop_vectors
from .generate_control_golden_vectors import write_golden_vectors
from .tri import (ACCEL_SCALE, ALLOCATOR_MASS, TORQUE_SCALE, PositionSegments,
                  Reference, candidate, native_inputs)


ROOT = Path(__file__).resolve().parents[2]
PX4 = "6ea3539157ca358c70a515878b77077af7d4611d"
TRI_SOURCES = {
    "ControlAllocator.cpp": "03a400dd9137313c043284d0d8da81a29d6f7f1a698f0ba7433b58e3cf751b5e",
    "MulticopterRateControl.cpp": "f7f565c15310b27d6e3fb0dd8ee0e37f2c8ede3e6f231fb9279bb4a8e75f5fea",
    "mc_att_control_main.cpp": "df68433f51bd619f5714cd752a476e721b4c7b1f2011e1c2fda26632033ba861",
    "ControlAllocationTriVector.cpp": "c469b6093b289fc157158fcbdc1324959a97d71f3a8efe241bbd09c21c3f08a5",
    "TriVectorConfig.hpp": "770b305c68d70475fc110d41c104c8790e3dcc1f4d7712ed66bf5656dee2208f",
    "PositionControl.cpp": "2cad85b8fa3052ede8f30249439022444d9b2408bdf59fe0ac374d32b73cc1b2",
    "StickAccelerationXY.cpp": "5ef9b3e3df4a823ea954ee34d6a8544880e9b5abbef7993738d16626f5977520",
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, data):
    with path.open("x", encoding="utf-8") as out:
        json.dump(data, out, ensure_ascii=False, sort_keys=True, indent=2, allow_nan=False,
                  default=lambda x: x.tolist())
        out.write("\n")


def segment_cases(paper):
    """只将缺省的原始输入编码为字符串。失效行没有任何数值结果。"""
    segments = PositionSegments(paper)
    events = [
        ("locked", [0.1, -0.1], 0.0), ("hold", [0.1, -0.1], 0.0),
        ("move", ["NaN", "NaN"], 0.25), ("reverse", ["NaN", "NaN"], -0.25),
        ("brake", ["NaN", "NaN"], 0.0), ("relock", [2.4, -3.2], 0.0),
        ("integrate", [2.4, -3.2], 0.0), ("one_missing", ["NaN", 0.0], 0.0),
        ("mixed", ["Inf", "NaN"], 0.0), ("bad_v", ["NaN", "NaN"], "-Inf"),
        ("recover", [2.4, -3.2], 0.0), ("duplicate", [0.0, 0.0], 0.0),
        ("continue", [2.4, -3.2], 0.0), ("bad_thrust", [2.4, -3.2], 0.0),
        ("touch", [5.4, -3.2], 0.0), ("restart", [2.4, -3.2], 0.0),
    ]
    stamp = 990_000
    for i, (name, xy, vx) in enumerate(events):
        if name != "duplicate":
            stamp += 10_000
        ref = dict(timestamp_us=stamp - 2000, position_ned_m=xy + [-1.0],
                   velocity_ned_m_s=[vx, 0.0, 0.0], acceleration_ned_m_s2=[0.2, -0.1, 0.0],
                   yaw_rad=0.4, yawspeed_rad_s=0.0)
        sample = dict(stamp=stamp, position=[0, 0, -1] if i < 5 else [2.4, -3.2, -1],
                      velocity=[0.02 * i, -0.08, 0.04],
                      thrust_ned=[0.125, -0.0625, 1.01 if name == "bad_thrust" else -0.5],
                      torque_frd=[0.125, -0.25, 0.5])
        result = segments.update(reference=Reference(**ref), **sample)
        yield dict(event=name, reference=ref, sample=sample, **asdict(result))


def wrench_cases():
    """同一侧向力在不同姿态下的回代及未裁剪边界。"""
    for name, rotation, t_vec, torque in (
        ("level", np.eye(3), [-24.5, 49, 98], [4.75, -9.5, 12.5]),
        ("yaw90", [[0, -1, 0], [1, 0, 0], [0, 0, 1]], [-24.5, 49, 98], [4.75, -9.5, 12.5]),
        ("inverted", np.diag([1, -1, -1]), [-24.5, 49, 98], [4.75, -9.5, 12.5]),
        ("positive_down", np.eye(3), [-24.5, 49, -98], [4.75, -9.5, 12.5]),
        ("unit", np.eye(3), [-196, 196, 0], [38, -38, 25]),
        ("outside", np.eye(3), [-197, 196, -198], [38, -39, 26]),
    ):
        raw = candidate(t_vec, torque, rotation)
        known = None
        if not raw.outside_unit_range.any():
            u, tau = native_inputs(raw.thrust_ned, raw.torque_frd)
            known = dict(acceleration_ned_m_s2=u, torque_frd_nm=tau)
        yield dict(case=name, rotation_ned_from_frd=rotation, t_vec_ned_n=t_vec,
                   torque_frd_nm=torque, candidate=asdict(raw), known=known)


def write_cases(directory):
    fixture = angular.load_attitude_fixture_context()
    save(directory / "tri_cases_v1.json", dict(
        schema=1, fixture=fixture.watermark, paper_sha256=paper_default_sha256(),
        px4_base=PX4, tri_workspace_sha256=TRI_SOURCES, allocator_mass_kg=ALLOCATOR_MASS,
        acceleration_scale_m_s2=ACCEL_SCALE, torque_scale_frd_nm=TORQUE_SCALE,
        outside_order=["thrust_n", "thrust_e", "thrust_d", "roll", "pitch", "yaw"],
        segments=list(segment_cases(load_paper_default())), wrenches=list(wrench_cases())))


def vector(data, prefix):
    return np.column_stack([data[f"{prefix}_{axis}"] for axis in "xyz"])


def metrics(time, error, rho, final_width, control):
    """开包络逐样本检查。分别记录首次进入和最后一次进入终值带。"""
    margin = rho - np.abs(error)
    inside = np.all(np.abs(error) < final_width, axis=1)
    first = np.flatnonzero(inside)
    stable = np.flatnonzero(np.logical_and.accumulate(inside[::-1])[::-1])
    return dict(min_margin=margin.min(), touches_or_exits=int(np.sum(np.any(margin <= 0, axis=1))),
                peak=np.abs(error).max(axis=0), rms=np.sqrt(np.mean(error**2, axis=0)),
                final_abs=np.abs(error[-1]), control_tv=np.abs(np.diff(control, axis=0)).sum(axis=0),
                first_s=time[first[0]] if first.size else None,
                settled_s=time[stable[0]] if stable.size else None,
                mean_norm_after_first=np.linalg.norm(error[first[0]:], axis=1).mean() if first.size else None)


def strict_initial_conditions(clearance, final_width, bound, b, c):
    """审查 B 的两项严格不等式。交叉相乘前须独立保证分母为正。"""
    return ((bound < np.minimum(final_width, clearance))
            & (c * (clearance - bound) > np.abs(b)))


def sampled_bounds(channel, residual, error, beta, rho):
    """M1 审查 A/B 的全段样本诊断。δ 为事后样本最大值，不外推到连续时间。"""
    delta = np.max(np.linalg.norm(residual, axis=1))
    k = channel.control.k_diagonal.min()
    bound = delta / (channel.control.lambda_diagonal * k)
    limits = channel.performance_envelope
    # 两路闭环初导数均为零。只审查全段单一界，不猜测收敛时刻。
    passed = strict_initial_conditions(limits.rho_0 - np.abs(error[0]), limits.rho_inf,
                                       bound, limits.l * error[0], channel.preset_error_trajectory.c)
    return dict(delta_sample=delta, d_sample=bound, single_bound_conditions=passed,
                min_z_slack=np.min(bound - np.abs(error - beta)),
                min_triangle_slack=np.min(bound + np.abs(beta) - np.abs(error)),
                min_sufficient_margin=np.min(rho - np.abs(beta) - bound))


def project_closed_loop(directory):
    """仅将两路论文控制量投影到 Tri 指令尺度，绝不回灌标称模型。"""
    _, pos = plots._read_csv(directory / "closed_loop_position_v1.csv")
    _, att = plots._read_csv(directory / "closed_loop_attitude_v1.csv")
    if not np.array_equal(pos["timestamp_us"], att["timestamp_us"]):
        raise ValueError("不能拼接异步闭环序列")
    time = pos["time_s"]
    force, torque = vector(pos, "force_ned_n"), vector(att, "torque_frd_n_m")
    rotation = np.stack([att[f"rotation_ned_from_frd_r{i}c{j}"]
                         for i in range(3) for j in range(3)], axis=1).reshape(-1, 3, 3)
    names = ["thrust_n", "thrust_e", "thrust_d", "roll", "pitch", "yaw"]
    axes = []
    with (directory / "tri_projection_v1.csv").open("x", newline="") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(["timestamp_us"] + names + ["force_frd_n_" + a for a in "xyz"]
                        + ["outside_" + a for a in names] + ["positive_down"])
        for stamp, t, tau, r in zip(pos["timestamp_us"], force, torque, rotation, strict=True):
            raw = candidate(t, tau, r)
            axes.append(np.r_[raw.thrust_ned, raw.torque_frd])
            writer.writerow([int(stamp), *axes[-1], *raw.force_frd_n,
                             *raw.outside_unit_range.astype(int), int(raw.positive_down)])
    axes = np.asarray(axes)
    paper = load_paper_default()
    save(directory / "tri_metrics_v1.json", dict(
        position=metrics(time, vector(pos, "tracking_error_ned_m"), vector(pos, "rho_ned_m"),
                         paper.position.performance_envelope.rho_inf, force),
        attitude=metrics(time, vector(att, "qv"), vector(att, "rho"),
                         paper.attitude.performance_envelope.rho_inf, torque),
        position_bounds=sampled_bounds(
            paper.position, vector(pos, "true_disturbance_ned_m_s2") - vector(pos, "disturbance_hat_ned_m_s2"),
            vector(pos, "tracking_error_ned_m"), vector(pos, "beta_ned_m"), vector(pos, "rho_ned_m")),
        attitude_bounds=sampled_bounds(
            paper.attitude, vector(att, "true_disturbance_frd_rad_s2") - vector(att, "disturbance_hat_frd_rad_s2"),
            vector(att, "qv"), vector(att, "beta"), vector(att, "rho")),
        samples=len(time), outside_count=np.sum(np.abs(axes) > 1, axis=0),
        peak_normalized=np.max(np.abs(axes), axis=0), positive_down_count=int(sum(axes[:, 2] > 0))))
    return pos, att, axes


def extra_plots(directory, label, pos, att, axes):
    """观测器状态与创新同量纲，归一化量独立绘制。"""
    time = pos["time_s"]
    for stem, title in (("states", "Observer states and innovations"),
                        ("projection", "Tri projection of paper commands (unclipped)")):
        fig, grid = plots._new_figure(title)
        for row, (data, prefixes, units) in enumerate((
            (pos, ("velocity_ned_m_s", "h_v_ned_m_s", "innovation_ned_m_s"), "m/s"),
            (att, ("angular_velocity_frd_rad_s", "h_omega_frd_rad_s", "innovation_frd_rad_s"), "rad/s"),
        )):
            for column, axis in enumerate(grid[row]):
                name = ("NED" if row == 0 else "FRD") + " " + "XYZ"[column]
                if stem == "states":
                    for prefix, legend in zip(prefixes, ("measurement", "h", "innovation"), strict=True):
                        axis.plot(time, vector(data, prefix)[:, column], label=legend)
                    axis.set_title(name)
                    axis.set_ylabel(units)
                else:
                    values = axes[:, 3 * row + column]
                    axis.plot(time, values, color=plots.COLORS[row], label="candidate")
                    flagged = np.abs(values) > 1
                    if row == 0 and column == 2:
                        flagged |= values > 0
                    axis.scatter(time[flagged], values[flagged], s=12, c="red", label="flagged")
                    axis.set_title(("Thrust " if row == 0 else "Torque ") + name)
                    axis.set_ylabel("Normalized [1]")
        plots._finish_axes(grid)
        plots._add_watermark(fig, label)
        plots._save_figure(fig, directory, "tri_" + stem)


def plot_segments(directory, label):
    """按事件序号保留所有拒绝拍和重复拍，不跨缺口连线。"""
    rows = json.loads((directory / "tri_cases_v1.json").read_text())["segments"]
    x = np.arange(len(rows))
    fig, (top, bottom) = plots.plt.subplots(2, 1, sharex=True, figsize=plots.FIGSIZE_INCH)
    fig.subplots_adjust(left=0.19, right=0.97, bottom=0.29, top=0.89, hspace=0.20)
    fig.suptitle("Tri position reference and ESO resets  |  paired inputs, 10 ms except duplicate")
    states = list(dict.fromkeys(row["status"] for row in rows))
    for i, row in enumerate(rows):
        status = row["status"]
        color = {"integrated": "#0072B2", "initialized": "#009E73",
                 "HorizontalPositionUnset": "#D55E00", "duplicate": "#777777"}.get(status, "#A00035")
        top.scatter(i, states.index(status), color=color, s=38)
    top.set_yticks(range(len(states)), states)
    top.set_ylim(-0.6, len(states) - 0.4)
    for key, legend, color in (("h_ned_m_s", "h (north)", "#0072B2"),
                               ("innovation_ned_m_s", "innovation (north)", "#D55E00")):
        values = [r["values"][key][0] if r["values"] is not None else np.nan for r in rows]
        bottom.plot(x, values, "o-", label=legend, color=color)
    bottom.legend(loc="upper left")
    bottom.set_ylabel("Velocity [m/s]")
    bottom.set_xticks(x, [r["event"] for r in rows], rotation=38, ha="right")
    plots._add_watermark(fig, label)
    plots._save_figure(fig, directory / "figures", "tri_segments")


def generate(directory):
    directory.mkdir(parents=True, exist_ok=False)
    for module, simulate in ((linear, linear.generate_position_scenario),
                             (angular, angular.generate_attitude_scenario)):
        for name in module.SCENARIOS:
            scenario = simulate(name, seed=20261118)
            csv_path, _ = module.write_scenario(scenario, directory)
            print(csv_path.name, len(scenario.time_s), flush=True)
    write_golden_vectors(directory)
    write_closed_loop_vectors(directory)
    write_cases(directory)
    data = project_closed_loop(directory)
    figs = directory / "figures"
    base_label = (f"Tri {PX4[:10]} + workspace  |  paper {paper_default_sha256()[:12]}  |  "
                  "offline v1, sample dt 10 ms  |  ")
    context = base_label + "setpoint, step 2 s, sine 8 s"
    plots.generate_reproduction_plots(directory, figs, context)
    fixture = angular.load_attitude_fixture_context().watermark
    extra_plots(figs, fixture + "  |  " + context, *data)
    plot_segments(directory, fixture + "  |  " + base_label + "event index, lock / release / relock")
    sources = [p for p in Path(__file__).resolve().parent.glob("*.py")
               if p.name != "generate_cpp_fixtures.py"]
    sources.extend(ROOT / "config" / name for name in
                   ("paper_default.yaml", "m2_fixture.yaml", "m2_fixture_metadata.yaml"))
    save(directory / "tri_m2_manifest.json", dict(
        schema=1, fixture=angular.load_attitude_fixture_context().watermark,
        paper=load_paper_default().paper.source_sha256, px4_base=PX4, tri_workspace_sha256=TRI_SOURCES,
        python=platform.python_version(), numpy=np.__version__, seed=20261118,
        source_sha256={str(p.relative_to(ROOT)): sha(p) for p in sources},
        assets_sha256={str(p.relative_to(directory)): sha(p)
                       for p in directory.rglob("*") if p.is_file()}))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", required=True, type=Path)
    generate(parser.parse_args().output_dir)
