# 仿真图像精选

整理日期：2026-11-28。所有图片来自电脑中的 PX4＋Gazebo x500 仿真，不是实物试飞。优先展示阶段 6 正式 20 场配对试验；完整结果为 19/20，G5 未关闭。图片保留原始文件，不另复制。

模式 0 为 PX4 原生基线；模式 1 为只观测的影子模式；模式 2 为有限幅的补偿模式；模式 3 为完整控制模式。汇总曲线通常以各种子的中位数作实线、全距作阴影；不能用中位数替代逐场验收。

## 1. 四模式跟踪效果

包含估计位置误差、仿真真值位移误差、偏航误差及 CPU 占用。起飞单列，正式主评分窗为 10–21 s，不应将早期起飞差异当作稳态控制性能差异。

![四模式跟踪效果](evidence/stage6/t13_report/figures/t13_tracking.png)

## 2. 故障响应与倾角

五行依次是位置复位、位置断流、单电机变化率限制、总推力余量不足、偏航余量不足。左列是分配残差，右列是仿真真值倾角；右列红虚线为 90°。图中只显示故障附近片段，完整故障到上锁窗口的通过结论来自逐场回放。

![故障响应与倾角](evidence/stage6/t13_report/figures/t13_faults.png)

## 3. ESO 扰动估计与包络余量

展示三轴平动／转动扰动估计和模式 3 的包络余量。这里的估计曲线不等于经过独立实测验证的真实扰动。

![ESO 扰动估计与包络余量](evidence/stage6/t13_report/figures/t13_observer.png)

## 4. 力矩与推力指令

展示分配器接收的归一化滚转、俯仰、偏航力矩与 FRD 竖直推力，不是以 N 或 N·m 为单位的实测输出。

![力矩与推力指令](evidence/stage6/t13_report/figures/t13_wrench.png)

## 5. 完整控制模式的滑模量

用于观察位置与姿态通道的滑模变量变化，结合上面的跟踪误差和限幅曲线一起读。

![完整控制模式滑模量](evidence/stage6/t13_report/figures/t13_sliding.png)

## 6. 当前未通过项：力矩撤载响应

1302／模式 3 的冻结窗口响应比为 0.01377，低于 0.1 下限。该图用于保留和定位失败，不能以其它窗口的结果替代当前验收。

![力矩撤载响应诊断](evidence/stage6/torque_edge_diagnosis.png)

## 历史图像入口

以下图像保留作算法说明或历史问题对照，不代表本轮新代码、新固件的最终结果。

| 图片 | 用途 |
|---|---|
| [M2 跟踪与包络](figures/m2/m2_tracking_envelopes.png) | 早期算法仿真 |
| [M2 ESO 估计](figures/m2/m2_eso_estimates.png) | 早期算法仿真 |
| [M2 滑模量](figures/m2/m2_sliding_vectors.png) | 早期算法仿真 |
| [M2 控制输入](figures/m2/m2_control_inputs.png) | 早期算法仿真 |
| [历史 T12 完整控制](figures/t12_full_control.png) | 历史故障及回退 |
| [历史 T11 回到模式 0](figures/t11_mode0_return.png) | 历史模式切换 |
| [阶段 1：1303 模式 3](figures/stage1_1303_m3.png) | 早期故障定位 |
| [阶段 1：1304 模式 0](figures/stage1_1304_m0.png) | 早期故障定位 |
| [阶段 1：1304 模式 3](figures/stage1_1304_m3.png) | 早期故障定位 |

依据：[阶段 6 总报告](stage6_g5_report.md)、[正式 T13 报告](evidence/stage6/t13_report/m8_t13_report.md)、[证据哈希索引](evidence/stage6/artifact_index.json)。
