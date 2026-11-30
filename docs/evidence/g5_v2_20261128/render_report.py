"""Publish the observed v1/v2 matrix and G5 decision, without altering verdicts."""
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

out = Path(__file__).resolve().parent
docs = out.parents[1]
review = json.loads((out / 'review.json').read_text())
gate = json.loads((out / 'g5_review.json').read_text())
freeze = json.loads((out / 'freeze.json').read_text())
rows = review['flights']
closed = gate['G5'] == 'PASS_CLOSED'
yes = lambda value: '通过' if value else '失败'

lines = [
    '# G5 v2：完整四模式二十场配对验收', '',
    '日期：2026-11-28（Asia/Shanghai）。', '',
    ('**G5 可以关闭。**' if closed else '**G5 仍不能关闭。**') +
    f" 本轮完整采集 {gate['formal_flights']} 场；v2 {gate['revised_passed']}/20，"
    f"旧 v1 对照 {gate['legacy_passed']}/20。独立解包复算 {gate['archive_verified_flights']}/20 场逐项一致。", '',
    f"采用预先冻结的 `{gate['contract']}`，SHA-256 `{gate['contract_sha256']}`。"
    '仅将力矩响应项从闭环净响应迁移到实际载荷与动态残差验证；所有其它原检查及阶段 6 安全复核保持。'
    '旧判据完整重算、并列展示，历史阶段 6 的 19/20 与 G5 失败记录未改写。', '',
    '## 新旧判据对照', '',
    '[版本化合同](g5_torque_response_v2.md)规定同一 15–90 ms 窗口，实测力矩前后值必须逐轴匹配，'
    '生效延迟在 0–12 ms，外载残差比在 (0.1, 2.5)，动态平衡误差绝对值 <0.15。'
    '共同脉冲加／撤载及 1305 故障偏航力矩全部纳入。', '',
    '| 检查 | 本轮结果 |', '|---|---|',
    f"| 完整矩阵／配对 | {len(rows)}/20；{yes(review['complete_matrix'] and all(r['revised_checks'].get('paired_inputs', False) for r in rows))} |",
    f"| v2 力矩事件 | {gate['torque_edges_passed']}/{gate['torque_edges']} |",
    f"| 故障至上锁正立 | {gate['remained_upright']}/20 |",
    f"| 正立落地 | {gate['upright_landing']}/20 |",
    f"| 逐场附加安全复核 | {sum(r['revised_checks'].get('stage6_safety_review', False) for r in rows)}/20 |",
    f"| Python／ROS 回归 | {gate['validation']['pytest']}／{gate['validation']['colcon']} 项通过 |",
    f"| 继承 T12 | {gate['t12_carried_forward']}/18；66 个控制源码／配置文件与阶段 6 逐字节一致 |",
    f"| 独立归档复算 | {gate['archive_verified_flights']}/20，全部发布指标相同 |", '',
    '## 逐场结果', '',
    '下表的“旧撤载比”精确使用 v1 的惯量与四元数算法；“外载残差比”使用 v2 的合成惯量，'
    '不能把两列直接相减当作电机贡献。完整加载／撤载／故障边沿、每项布尔检查和数值见机器结果。', '',
    '| 种子 | 模式 | RMS m | 旧撤载比 | 外载残差比 | 最大平衡误差 | 故障峰值 ° | v1 | v2 |',
    '|---|---:|---:|---:|---:|---:|---:|---|---|',
]
for row in rows:
    edges = row['torque_diagnosis'].get('edges', [])
    off = next((e for e in edges if e['event'] == 'load_3'), {})
    balance = max((abs(e['unexplained_ratio']) for e in edges), default=float('nan'))
    peak = row['safety'].get('recovery', {}).get('peak_tilt_deg', float('nan'))
    lines.append(f"| {row['seed']} | {row['mode']} | {row['legacy_metrics']['rms_m']:.4f} | "
                 f"{row['legacy_metrics']['torque_step_ratio'][1]:.5f} | {off.get('external_residual_ratio', float('nan')):.5f} | "
                 f"{balance:.5f} | {peak:.3f} | {yes(all(row['legacy_checks'].values()))} | "
                 f"{yes(all(row['revised_checks'].values()))} |")
lines += ['', '![完整矩阵](evidence/g5_v2_20261128/matrix.png)', '', '## 四模式配对统计', '',
          '每个模式均使用五个相同种子，不挑选最佳场。差值为同一种子相对于模式 0 的 RMS 差，负值表示更低。', '',
          '| 模式 | 平均 RMS m | 平均真值 RMS m | 配对 RMS 差均值 m | 配对差最小／最大 m | 平均 CPU % |',
          '|---|---:|---:|---:|---:|---:|']
for mode in range(4):
    subset = [r['legacy_metrics'] for r in rows if r['mode'] == mode]
    diffs = [r['rms_m'] - next(b['legacy_metrics']['rms_m'] for b in rows if b['seed']==r['seed'] and b['mode']==0)
             for r in subset]
    if subset:
        lines.append(f"| {mode} | {np.mean([r['rms_m'] for r in subset]):.4f} | "
                     f"{np.mean([r['truth_rms_m'] for r in subset]):.4f} | {np.mean(diffs):+.4f} | "
                     f"{min(diffs):+.4f}／{max(diffs):+.4f} | {np.mean([r['cpu_percent'] for r in subset]):.2f} |")
lines += ['', '[跟踪与资源曲线](evidence/g5_v2_20261128/figures/t13_tracking.png) · '
          '[控制量](evidence/g5_v2_20261128/figures/t13_wrench.png) · '
          '[ESO 与包络](evidence/g5_v2_20261128/figures/t13_observer.png) · '
          '[滑模误差](evidence/g5_v2_20261128/figures/t13_sliding.png) · '
          '[故障回退](evidence/g5_v2_20261128/figures/t13_faults.png)', '', '## 旧判据失败保留', '']
if gate['legacy_failures']:
    for r in gate['legacy_failures']:
        lines.append(f"- {r['seed']}／{r['mode']}：" + '、'.join(r['checks']) + '。')
else:
    lines.append('本轮 v1 对照未失败；历史原失败仍保留，不能因此否认其测量缺陷。')
lines += ['', '## 新判据结论与边界', '']
if closed:
    lines += ['本轮 v2 20/20、44/44 力矩事件及所有保留的安全门槛通过，归档独立复算一致，'
              '因此依据 v2 合同将 G5 记录为 `PASS_CLOSED`。这满足进入 M9 HIL／无桨验证的前置门槛；'
              '不代表 M9 已完成，也不构成带桨实飞验收。']
else:
    for r in gate['failures']:
        lines.append(f"- {r['seed']}／{r['mode']}：" + '、'.join(r['checks']) + '。')
    for r in gate['errors']:
        lines.append(f"- {r['seed']}／{r['mode']}：{r['error']}")
    lines.append('保留全部失败和整轮数据；未调阈值、未替换单场、未用历史通过场拼接矩阵。')
lines += ['', '## 运行版本与证据', '',
          f"- 节点实体 ELF：`{freeze['node_binary_sha256']}`；阶段 6 同源重编译版本。",
          f"- 固件实体 ELF：`{freeze['firmware_sha256']}`；与阶段 6 一致。",
          f"- 审计插件 ELF：`{freeze['audit_plugin_sha256']}`。",
          '- 模式顺序固定为每种子 3、0、1、2，五个种子完整连续执行；每场新建仿真实例。'
          '参数、模型、初始状态和参考轨迹按原配对合同核验。',
          '- 合同、源码、二进制及前置测试在首场前冻结；每场检查哈希与冻结时间。'
          '节点归档为实体文件，规避上一轮发现的构建目录符号链接问题。', '',
          '[机器 G5 结论](evidence/g5_v2_20261128/g5_review.json) · '
          '[完整新旧指标](evidence/g5_v2_20261128/review.json) · '
          '[原始证据与复算入口](evidence/g5_v2_20261128/README.md) · '
          '[证据哈希](evidence/g5_v2_20261128/artifact_index.json)', '']
(docs / 'g5_v2_report.md').write_text('\n'.join(lines))

fig, axes = plt.subplots(2, 2, figsize=(11, 8))
panels = [('Tracking RMS [m]', lambda r: r['legacy_metrics']['rms_m'], 'YlGnBu', None, None, '.3f'),
          ('Legacy torque-removal ratio', lambda r: r['legacy_metrics']['torque_step_ratio'][1], 'RdYlGn', 0, 1.2, '.3f'),
          ('v2 external torque-removal residual', lambda r: next(e for e in r['torque_diagnosis']['edges'] if e['event']=='load_3')['external_residual_ratio'],
           'coolwarm', .8, 1.2, '.3f'),
          ('Fault-window peak tilt [deg]', lambda r: r['safety']['recovery']['peak_tilt_deg'], 'YlOrRd', 0, 90, '.2f')]
for ax, (title, value, cmap, vmin, vmax, fmt) in zip(axes.flat, panels):
    values = np.full((5, 4), np.nan)
    for r in rows:
        try:
            values[r['seed']-1301, r['mode']] = value(r)
        except (KeyError, StopIteration):
            pass
    im = ax.imshow(values, cmap=cmap, vmin=vmin, vmax=vmax, aspect='auto')
    for i in range(5):
        for j in range(4):
            ax.text(j, i, format(values[i, j], fmt), ha='center', va='center', fontsize=9,
                    bbox=dict(facecolor='white', alpha=.7, edgecolor='none', pad=1))
    ax.set_xticks(range(4), ['Mode 0', 'Mode 1', 'Mode 2', 'Mode 3'])
    ax.set_yticks(range(5), range(1301, 1306))
    ax.set_title(title)
    fig.colorbar(im, ax=ax, shrink=.85)
fig.suptitle(f"G5 v2: {gate['revised_passed']}/20 | legacy v1: {gate['legacy_passed']}/20 | {gate['G5']}")
fig.tight_layout()
fig.savefig(out / 'matrix.png', dpi=150)
plt.close(fig)
index = [dict(path=p.relative_to(out).as_posix(), bytes=p.stat().st_size,
              sha256=hashlib.sha256(p.read_bytes()).hexdigest())
         for p in sorted(out.rglob('*')) if p.is_file() and p.name != 'artifact_index.json'
         and '__pycache__' not in p.parts]
(out / 'artifact_index.json').write_text(json.dumps(index, indent=2) + '\n')
