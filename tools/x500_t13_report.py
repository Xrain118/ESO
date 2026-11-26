"""Render the T13 acceptance report from paired trial statistics and sampled curves."""

import matplotlib.pyplot as plt
import numpy as np

from x500_t13_scenario import CASES

COLORS = ["#27324b", "#638857", "#ac5c15", "#167d9c"]
FAULTS = {
    "reset_position": "位置复位",
    "drop_position": "定位断流",
    "motor_slew": "单电机速率饱和",
    "collective_authority": "总推力余量不足",
    "yaw_authority": "偏航力矩余量不足",
}


def plot(directory, grid, trials):
    directory.mkdir(parents=True, exist_ok=True)
    grouping = [[c for s, c in trials if s["mode"] == m] for m in range(4)]

    def panel(ax, key, label, index=None, span=(0.0, 21.0), modes=range(4)):
        mask = (grid >= span[0]) & (grid < span[1])
        for m in modes:
            y = np.array([v[key] if index is None else v[key][:, index] for v in grouping[m]])[:, mask]
            if not np.isfinite(y).any():
                continue
            ax.fill_between(
                grid[mask], np.min(y, axis=0), np.max(y, axis=0), color=COLORS[m], alpha=0.12, lw=0
            )
            ax.plot(grid[mask], np.median(y, axis=0), c=COLORS[m], lw=1.4, label=f"Mode {m}")
        ax.set_ylabel(label)
        ax.set_xlabel("Time from trajectory start [s]")
        ax.grid(alpha=0.22)
        for left, right in ((11, 15), (16, 16.5)):
            ax.axvspan(left, right, color="grey", alpha=0.08, linewidth=0)

    def save(fig, name):
        fig.tight_layout()
        fig.savefig(directory / name, dpi=145, facecolor="white")
        plt.close(fig)

    fig, axes = plt.subplots(2, 2, figsize=(10.2, 6.3))
    for ax, key, label in zip(
        axes.flat,
        ("error", "truth_error", "yaw", "cpu"),
        (
            "EKF position error [m]",
            "Plant displacement error [m]",
            "Yaw error [rad]",
            "Companion CPU [% of core]",
        ),
    ):
        panel(ax, key, label)
    axes[0, 0].legend(ncol=2, fontsize=8)
    save(fig, "t13_tracking.png")
    fig, axes = plt.subplots(2, 2, figsize=(10.2, 6.2))
    for i, ax in enumerate(axes.flat):
        panel(
            ax,
            "cmd",
            ["Roll torque", "Pitch torque", "Yaw torque", "FRD Z thrust"][i] + " [normalized]",
            i,
        )
    axes[0, 1].legend(ncol=2, fontsize=8)
    save(fig, "t13_wrench.png")
    fig, axes = plt.subplots(4, 2, figsize=(10.2, 10.5))
    for i in range(3):
        panel(axes[i, 0], "eso", "NED " + "NED"[i] + " disturbance [m/s²]", i, (10.0, 21.0), (1, 2, 3))
        panel(
            axes[i, 1],
            "eso",
            "FRD " + "xyz"[i] + " disturbance [rad/s²]",
            i + 3,
            (10.0, 21.0),
            (1, 2, 3),
        )
    panel(axes[3, 0], "margin", "Min position envelope margin [m]", 0, (10.0, 21.0), (3,))
    panel(axes[3, 1], "margin", "Min attitude envelope margin [-]", 1, (10.0, 21.0), (3,))
    axes[0, 0].legend(ncol=3, fontsize=8)
    save(fig, "t13_observer.png")
    fig, axes = plt.subplots(1, 2, figsize=(10.2, 3.3))
    for j, ax in enumerate(axes):
        for i, axis in enumerate("xyz"):
            y = np.array([v["sliding"][:, 3 * j + i] for v in grouping[3]])
            mask = (grid >= 10) & (grid < 21)
            ax.plot(grid[mask], np.median(y[:, mask], axis=0), label=axis)
        ax.grid(alpha=0.22)
        ax.set_xlabel("Time from trajectory start [s]")
        ax.set_ylabel(["Position sliding [m/s]", "Attitude sliding [1/s]"][j])
        ax.legend(ncol=3)
    save(fig, "t13_sliding.png")
    fig, axes = plt.subplots(len(CASES), 2, figsize=(10.8, 10.0), sharex=True)
    for (seed, fault), (ax, tilt_ax) in zip(CASES.items(), axes):
        for s, c in trials:
            if s["seed"] != seed:
                continue
            mask = (grid >= 22.5) & (grid < 25.95)
            ax.plot(
                grid[mask] - 23,
                np.max(abs(c["res"][mask]), axis=1),
                label=f"Mode {s['mode']}",
                color=COLORS[s["mode"]],
            )
            tilt_ax.plot(grid[mask] - 23, c["tilt"][mask], color=COLORS[s["mode"]])
        tilt_ax.axhline(90, color="#b32e36", ls="--", lw=0.8)
        tilt_ax.axvspan(0, 1.35, color="grey", alpha=0.1)
        tilt_ax.set_ylabel("True tilt [deg]")
        tilt_ax.grid(alpha=0.22)
        ax.axhline(0.05, color="#b32e36", ls="--", lw=0.8)
        ax.axvspan(0, 1.35, color="grey", alpha=0.1)
        ax.set_title(f"{seed}  {fault.replace('_',' ')}", loc="left", fontsize=10)
        ax.set_ylabel("Max |residual|")
        ax.grid(alpha=0.22)
    axes[0, 0].legend(ncol=4, fontsize=8)
    axes[-1, 1].set_xlabel("Time from fault injection [s]")
    axes[-1, 0].set_xlabel("Time from fault injection [s]")
    save(fig, "t13_faults.png")


def safety_findings(rows):
    lines = []
    for r in rows:
        if r["first_overturn_s"] is None:
            continue
        lines.append(
            f"种子 {r['seed']} 的模式 {r['mode']} 在{FAULTS[r['fault']]}工况发生大倾角。"
            f"故障后 {r['first_overturn_s']:.3f} s 真值倾角超过 90°，PX4 进入降落时倾角为 {r['land_entry_tilt_deg']:.1f}°，"
            f"峰值 {r['peak_fault_tilt_deg']:.1f}°，上锁时为 {np.rad2deg(r['upright_tilt_rad']):.1f}°。"
        )
    if lines:
        lines.append("M8 硬性安全门槛未通过，M9／HIL 入口保持关闭。")
    return [line + "\n" for line in lines]


def markdown(rows, supplements):
    n_pass = sum(all(s["checks"].values()) for s in rows)
    n = len(rows)
    head = rows[0]
    lines = [
        "# M8／T13 四模式 x500 SITL 验收",
        "",
        f"自动回放判定为 **{'通过' if n_pass==n else '未通过'}**。{n_pass}／{n} 场通过全部适用检查。每个种子的四场都进入统计。",
        "",
        *safety_findings(rows),
        "",
        "## 配对方法",
        "",
        f"使用 PX4 `{head['px4'][:12]}`、DDS/T11/T12 补丁、标准 x500 X 分配器和四路电机。固件二进制 SHA-256 为 `{head['firmware']}`。",
        "每场从同一零位姿、静止的新世界启动。每组先让模式 3 锁存 EKF 原点和偏航，再把这四个值传给三个原生位置 Offboard 任务。回放用各自的轨迹时钟核对实际参考的位置、速度、加速度、偏航及偏航速率，并核对地面真值、模型和配置哈希。",
        "轨迹先用 6 s 上升 1 m，悬停 4 s，再用 5 s 同时移动 NED [0.32, 0.20, −0.12] m 和偏航 0.25 rad。横向运动和三轴扭矩脉冲激励滚转、俯仰、偏航。模式 2 在第 8 秒悬停时接入，主评分窗为 [10, 21) s。起飞单列，着陆由 PX4 完成。",
        "基体质量由 2.00 增至 2.04 kg，基体主惯量增加 3%，质心平移 [1, −1, 0] mm，IMU 白噪声标准差增加 10%。PreGME 接收的位置反馈各延迟一个 DDS 样本。11–15 s 施加等效风载 ENU [0.30, −0.18, −0.20] N。16–16.5 s 施加 [0.45, 0.20, −0.35] N 和 [0.012, −0.014, 0.010] N·m。风载采用已知外力。",
        "位置与偏航主指标取 PX4 原始估计，在统一 20 Hz 网格上计算。故障至上锁的真值倾角须保持小于或等于 90°，着陆时还检查高度、速度和倾角。真值位移误差来自独立 ULog，按起点与初始航向配准。CPU 取节点进程单核占用，比较值受主机调度影响。",
        "",
        "## 跟踪与控制",
        "",
        "下表给出各模式全部种子的均值，峰值列取全部种子的最大值。回稳时间从 16.5 s 脉冲结束起算，要求随后到 21 s 的位置误差始终 ≤5 cm。",
        "",
        "|模式|位置 RMS（m）|真值位移 RMS（m）|位置峰值（m）|偏航 RMS（rad）|末 2 s 误差（m）|CPU（% 单核）|",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for m in range(4):
        subset = [s for s in rows if s["mode"] == m]
        avg = lambda k: np.mean([s[k] for s in subset])
        lines.append(
            f"|{m}|{avg('rms_m'):.4f}|{avg('truth_rms_m'):.4f}|{max(s['peak_m'] for s in subset):.4f}|{avg('rms_yaw_rad'):.4f}|{avg('steady_m'):.4f}|{avg('cpu_percent'):.1f}|"
        )
    lines += [
        "",
        "以同一种子的模式 0 为基线，以下为逐组配对的差值。负值表示该模式的估计位置 RMS 较小。",
        "",
        "|模式|平均 RMS 差（m）|种子间最小／最大差（m）|",
        "|---:|---:|---:|",
    ]
    for m in (1, 2, 3):

        def rms(seed, mode):
            return next(r["rms_m"] for r in rows if r["seed"] == seed and r["mode"] == mode)

        diff = [rms(seed, m) - rms(seed, 0) for seed in CASES]
        lines.append(f"|{m}|{np.mean(diff):+.4f}|{min(diff):+.4f}／{max(diff):+.4f}|")
    full = [r for r in rows if r["mode"] == 3]
    num_limited = sum(r["limited_output_samples"] for r in full)
    lines += [
        "",
        f"模式 3 使用 [0.06, 0.06, 0.035] 三轴力矩上限和 0.89 总推力上限。"
        f"全飞行段有 {num_limited} 个有效状态样本的发送值与物理需求直接换算值相差超过 10⁻⁵。"
        "模式 2 的三轴力矩及推力增量上限分别为 [0.012, 0.012, 0.010, 0.035]。当原生指令逼近边界，按 PX4 的实际顺序复算剩余余量。",
        "",
        "曲线实线为逐时刻种子中位数，阴影为全距。灰色时间带表示载荷作用期间。",
        "",
        "![跟踪与资源](figures/t13_tracking.png)",
        "",
        "![分配器输入](figures/t13_wrench.png)",
        "",
        "模式 0／1 要求分配器最终指令等于原生指令，且没有外部推力或力矩设定值。模式 2 检查四轴补偿幅度及变化率。模式 3 检查同拍配对、FRD 推力方向、各轴限幅、组合余量及变化率。四种模式都检查控制标志、四路有效电机、评分段残差 <0.05，位置 RMS <0.25 m、峰值 <0.50 m 和偏航峰值 <0.35 rad。",
        "",
        "## 故障与回退",
        "",
        "23 s 开始注入组内共同故障，1.35 s 后恢复。前两组在伴随节点接收端改变复位计数或暂停位置输入。后三组用 PX4 的电机变化率限制和 Gazebo 外力／力矩造成真实分配余量不足。单电机组只限制电机 0（全量程 120 s），另两组限制四台（30 s）。原生任务在第 26 秒停止外部心跳，触发 Offboard 丢失降落。模式 3 的保护停发列只统计保护锁存。破折号表示该模式没有保护停发事件，按任务停止心跳或显式退出结束。",
        "",
        "|种子／故障|模式|位置 RMS（m）|回稳（s）|评分段残差峰值|故障段残差峰值¹|保护停发（ms）|从注入到降落模式（s）|判定|",
        "|---|---:|---:|---:|---:|---:|---:|---:|---|",
    ]
    for s in rows:
        st = "—" if s["settling_s"] is None else f"{s['settling_s']:.2f}"
        stop = "—" if s["stop_ms"] is None else f"{s['stop_ms']:.0f}"
        verdict = (
            "通过"
            if all(s["checks"].values())
            else "失败 " + "、".join(k for k, v in s["checks"].items() if not v)
        )
        lines.append(
            f"|{s['seed']} {FAULTS[s['fault']]}|{s['mode']}|{s['rms_m']:.4f}|{st}|{s['residual_peak']:.2g}|{max(s['induced_residual_max']):.4f}|{stop}|{s['land_ms']/1000:.3f}|{verdict}|"
        )
    matched_motors = sum(r["motor_reconstruction_samples"] for r in rows)
    largest_error = max(r["motor_reconstruction_max_error"] for r in rows)
    lines.insert(
        lines.index("## 故障与回退"),
        f"按各场 ULog 中的旋翼几何从最终 wrench 独立重算四路电机。评分段共匹配 {matched_motors:,} 拍，逐电机最大归一化误差为 {largest_error:.2g}。\n",
    )
    overshoots = [r for r in rows if r["native_wrench_over_one_samples_in_fault"]]
    if overshoots:
        lines += [
            "",
            f"{len(overshoots)} 场在故障窗或回退接管后记录到原生分配前需求超出单位范围。"
            f"最大三轴原生／接管需求绝对值为 {max(max(r['fault_wrench_max_abs_including_handover'][:3]) for r in overshoots):.3f}。"
            "该读数来自分配器入口，回放另行检查各飞行阶段的四路最终电机指令均在 [0, 1] 内。",
        ]
    lines += [
        "",
        "¹ 取恢复、保护停发或进入降落中最早者以前的原始分配器样本。图中也保留切换到原生降落后的瞬态。单电机工况用 x500 几何把未分配 wrench 反算到各电机。总推力和偏航工况分别直接检查 FRD Z 推力和偏航力矩残差。",
        "",
        "![各组分配残差](figures/t13_faults.png)",
        "",
        "## ESO、包络与滑模量",
        "",
        "模式 1／2 取影子观测器输出。模式 3 取完整控制律当拍实际使用的两路扰动估计、包络余量和滑模量。模式 0 没有运行 ESO。",
        "",
        "![ESO 与包络](figures/t13_observer.png)",
        "",
        "![完整控制滑模量](figures/t13_sliding.png)",
        "",
        f"全部飞行的最大参考重算差为 {max(s['reference_max_error'] for s in rows):.2g}，载荷发布时间最大偏差为 {max(s['load_jitter_ms'] for s in rows):.1f} ms。模式 0 和 1 共用原生控制器，重启仿真仍有传感器与 DDS 调度差异。结论限于该模型、载荷和种子。",
        "",
        "## 证据与复现",
        "",
        "复现过程还从 ULog 真值在载荷边缘拟合速度、角速度斜率，投影到已知外力、力矩方向，检查机体确实受到扰动。力投影量包含飞控和空气动力响应。完整的分轴指标、指令总变差、限幅比例、分配残差、故障锁存原因、ULog 来源指纹及逐项布尔判定见 [metrics.json](evidence/t13/metrics.json)。采集、解包和离线回放命令见 [SITL 运行说明](sitl_x500.md#四模式配对验收)。",
        "",
    ]
    if "fixture-pilot" in supplements:
        p = supplements["fixture-pilot"]
        lines += [
            "## 夹具校验",
            "",
            f"联调阶段，同步发送清除与施加载荷使种子 1304 的向下外力没有生效。ULog 真值估算的载荷阶跃比为 {p['force_step_ratio'][-1]:.3f}，"
            f"对应 Z 推力残差峰值仅 {p['induced_residual_max'][5]:.5f}。将加载和卸载放在不同仿真步以后，重新采集了全部五组。"
            "正式报告要求每场的真值响应与施加载荷方向一致。联调录包单独归档。",
            "",
        ]
    if "short-loss" in supplements:
        p = supplements["short-loss"]
        failed_checks = [name for name, passed in p["checks"].items() if not passed]
        diagnostic_checks = (
            "全部附加检查通过。"
            if not failed_checks
            else "未通过的检查为 " + "、".join(failed_checks) + "。"
        )
        if "external_torque_response" in failed_checks:
            diagnostic_checks += (
                "共同扭矩脉冲加载／卸载边缘的真值投影比分别为 "
                f"{p['torque_step_ratio'][0]:.3f}／{p['torque_step_ratio'][1]:.3f}，"
                "检查区间为 (0.1, 2.5)。"
            )

        lines += [
            "## 回退时延诊断",
            "",
            f"对单电机故障另跑一场模式 3，仅把 PX4 的 Offboard 丢失时间从 0.5 s 缩短至 {p['offboard_loss_s']:.1f} s。"
            f"从注入到自动降落为 {p['land_ms']/1000:.3f} s，进入降落时倾角为 {p['land_entry_tilt_deg']:.1f}°，"
            f"峰值为 {p['peak_fault_tilt_deg']:.1f}°，上锁时为 {np.rad2deg(p['upright_tilt_rad']):.1f}°。"
            f"该场正立着陆检查{'通过' if p['checks']['upright_landing'] else '失败'}。{diagnostic_checks}该参数只用于此单场诊断。"
            "诊断结果单列在 [supplementary.json](evidence/t13/supplementary.json)。",
            "",
        ]
    upsets = [r for r in rows if r["first_overturn_s"] is not None]
    if upsets:
        lines += ["## G5 缺陷记录", ""]
        for seed in sorted({r["seed"] for r in upsets}):
            case = next(r["fault"] for r in upsets if r["seed"] == seed)
            modes = "／".join(str(r["mode"]) for r in upsets if r["seed"] == seed)
            lines.append(
                f"- {seed} {FAULTS[case]}，模式 {modes}。复现该种子后，对齐真实姿态和四路电机，"
                "从首次分配不足追踪到接管、解除电机约束和落地。"
            )
        lines += [
            "",
            "回到 M7 核对故障检测和原生姿态环恢复时序，同时核验原生控制在约束解除后的恢复。修复后重跑 T12 和完整 T13，再评审 G5。",
            "",
        ]
    return "\n".join(lines)
