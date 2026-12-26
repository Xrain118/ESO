# 大横滚试验的六轴候选离线诊断

原生 PX4 控制飞行。将同一时刻附近记录的观测状态、扰动估计与独立姿态参考交给已有的 [C++ 六轴控制候选](dragonfly_direct_control.md)，检查相对姿态误差、逐轴性能包络和六维未限幅需求。整个工具不初始化 ROS，不发布指令。所有行都只用作诊断。这里的越界是原生 PX4 飞行轨迹对照论文目标的结果，无法据此推断 PreGME 接管后的稳定性或抗扰效果。

## 在 WSL 复核

先在本分支使用 v1.16.2 的消息工作区构建 ESO。下列脚本以 C++17 单独编译离线工具，使用已有的 Eigen、yaml-cpp、OpenSSL、pyulog、系统 NumPy 和 ROS 消息反序列化库。请在仿真结束并通过影子验收后运行。

```bash
cd /home/ubuntu/ESO
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws/install/setup.bash
source install/local_setup.bash
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1
python3 -m pytest -q test/test_roll300_direct.py
python3 tools/check_roll300_direct.py ../Dragonfly/log/roll300_shadow_{01,03} \
    ../Dragonfly/log/roll300_probe_{reference_02,positive_02,negative_01}
```

[脚本](../tools/check_roll300_direct.py)只读取试次目录中的元数据、PX4 ULog 的 `vehicle_attitude_setpoint`、`trajectory_setpoint` 及 SQLite 录包中的 `/eso/pregme/status`。它核验模式、输出禁用、采样有效性、配置摘要、飞控提交与模型标定。时间倒退、未配对、超窗、非有限或参考不连续时拒绝计算。原始文件哈希和各次指标见[核对记录](validation/roll300_direct.json)。

脚本在 `build/roll300_checks/<试次名>/` 写入 `direct.csv` 和 `direct.json`。CSV 的 `timestamp_us` 是状态快照的仿真时间，`roll_s` 从机动开始计时。前三个力分量用 N、后三个质心力矩分量用 N·m，均为 FRD。六个 `u_*` 是预限幅归一化值。姿态与位置的最小余量分别以四元数向量分量和 m 表示，任一余量不大于零即越界。所有分量绝对值均小于等于 1 也不能保证六电机与六关节可实现。

## 参考和时序

- 机动段取独立事件记录的 100 秒。先核验 PX4 `trajectory_setpoint.position` 全段定点，且每帧影子参考位置与该点相同。因此期望速度和加速度取定点运动的解析导数零。原生速度与加速度设定含位置反馈，直接将其作为轨迹导数会重复引入反馈。
- 独立姿态使用 PX4 `vehicle_attitude_setpoint.q_d`。每帧按实际姿态的 `timestamp_sample` 选择当时或更早的最近参考。单次快照包括位置、姿态和角速度的采样时刻，跨通道时差及参考滞后均按原影子窗口检查，上限为 60 ms。累积差分使用每个参考本身的发布时间，预设轨迹分别用位置和姿态的采样时间。
- [离线计算器](../tools/roll300_direct.cpp)只移用了 ESO 历史版本 [a74384f 的参考差分](https://github.com/Xrain118/ESO/blob/a74384fab908635cebf168765cf49620a139f316/src/pregme_core/src/full_control.cpp#L546-L565)。保留四元数符号连续、前一帧角速度和角加速度变换、对数差分及原工程 20 Hz 低通。以机动前 1 s 的真实参考预热。PX4 角速度控制器设定含反馈，不作为独立参考的导数。
- 惯量和尺度从影子配置加载，增益和预设轨迹参数从冻结的 `paper_default.yaml` 读取。机动首帧的误差与导数初始化两条预设轨迹。直接调用现有 `envelope`、`preset_trajectory*` 和 `evaluate_direct_control`。用独立的四元数角距离核对核心的误差向量模。绝对姿态越过倒飞位仍可计算，接近半周的相对误差会被核心拒绝。
- 低速记录的 `q_d` 约为 20 Hz，无法保留 20 Hz 截止频率对应的全部动态。相邻参考间隔达到或超过 25 ms 时设置 `qd_undersampled`，这些记录只用来查找风险。高频记录保留约 125 Hz 的参考，仍属于事后配对，未验证在线获取与实时计算延迟。

## 试验结果

下表仅比较 `SDLOG_PROFILE=147` 的同带宽试次。位置包络和姿态包络按各分量严格约束，统计任一分量不满足的帧数。相对角是估计姿态与 PX4 实际期望姿态之间的三维角距离，与场景未滤波的横滚输入跟踪误差不同。

| 试次 | 帧数 | 相对角峰值 | 位置越界 | 姿态越界 | 归一化横滚力矩绝对峰值 | 仅取两条包络内峰值 |
|---|---:|---:|---:|---:|---:|---:|
| 无扰动 `roll300_probe_reference_02` | 5,008 | 7.161° | 29 | 159 | 0.9155 | 0.9155 |
| 正向 `roll300_probe_positive_02` | 5,005 | 7.156° | 442 | 261 | 0.9762 | 0.9307 |
| 负向 `roll300_probe_negative_01` | 5,003 | 7.154° | 523 | 186 | 0.9137 | 0.9124 |

三组实际参考相对姿态采样的最大滞后为 8 ms。三组均没有单轴归一量超过 1，仍存在位置或姿态包络越界。无扰动对照同样有姿态越界，不应把全部越界都归因于注入的外扰。正向试次在 36.338 s 的横滚力矩需求最大，筛掉包络外样本后仍达到 0.9307。需独立验证六轴联合可实现性和闭环跟踪，保留输出关闭。

旧 `roll300_shadow_01` 和 `roll300_shadow_03` 分别求值 5,022、5,035 帧，两次均有参考下采样警示。正向 01 录包中止、无扰动 01 机动时间序列不满足原验收，两次均未用于求值。
