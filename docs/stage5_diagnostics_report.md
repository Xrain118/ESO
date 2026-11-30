# 阶段 5：模式 3 遥测扩展、模式 1 影子候选与历史证据验收

> 归档存储更新（2026-11-30）：录包已迁到仓库外。执行本报告的解包或复算命令前，请按[归档索引与恢复方法](artifacts.md)恢复所需文件；历史指标与结论保持不变。

日期：2026-11-27。基线提交：`16e150b`（阶段 4 悬停接管专项通过后）。本阶段不放宽任何安全门控，不改动历史 `.db3` 消息二进制布局，保持全部历史录包原样可反序列化。

## 实施内容与边界

1. **模式 3 兼容诊断扩展与配置哈希**：
   - 保留 `/eso/pregme/full_trace`（`FullControlTrace`）与 `PregmeStatus` 布局不变；活动模式 3（及悬停预热）将实际参与当拍计算的 `ObserverPairing` 填入 `PregmeStatus` 的 `position_eso_*` 与 `attitude_eso_*`（含测量时刻 `position_eso_timestamp_sample`、`attitude_eso_timestamp_sample`、配对源时刻、状态、创新与扰动估计），消除模式 3 状态帧观测器时间戳为 `0` 的缺口。
   - 新增 `/eso/pregme/full_trace_v2`（`FullControlTraceV2`，无订阅者时不序列化），完整输出对齐状态、参考、两路 ESO 全状态与配对窗、包络 $\rho$ 与余量、预设误差轨迹 $(\beta,\dot{\beta},\ddot{\beta})$、期望四元数及滤波角速度/角加速度、相对四元数误差、滑模量、物理力/力矩、归一化原始与候选输出、裁剪位、持续裁剪位与故障位。`tools/analyze_full_trace.py` 提供 v1/v2 版本化读取与逐拍控制方程独立重建核验。
   - 为 [config/sitl_x500.yaml](../config/sitl_x500.yaml) 绑定 `fixture.id=sitl_x500_v1`、规范化 JSON 摘要 `42f828ab4137969844eb4d7c7c1bb9afc7d2e2ab90afccd0a12fb49171d0c0de` 与水印 `FIXTURE:sitl_x500_v1:42f828ab4137`；录制脚本派生修改配置时通过 `tools/profile_hash.py` 自动重算真实哈希，并在 T12/T13 回放中与 `PregmeStatus` 逐帧核对。
2. **模式 1 影子只读候选计算**：
   - 在 `pregme::FullController` 内提取共用 `compute_control_law`，新增 `evaluate_candidate` 与 `reset_tracking`，由节点维护独立于模式 3 的 `shadow_candidate_controller_` 实例。
   - 当 `VehicleLocalPositionSetpoint` 参考有效且新鲜、两路 ESO 估计有效时，逐拍输出有限的候选推力、力矩、包络余量和滑模量（`mode=1, candidate_valid=true, sent=false`）；参考缺失、含 `NaN` 或超时，或发生模式切换、估计器重置、时间纪元重置、包络越界时，立即重置候选跟踪并置 `candidate_valid=false`，同时两路 ESO 继续按自身输入正常积分，四个 `/fmu/in/*` 飞控输出话题发布计数恒为 `0`。
3. **`sensor_combined` 机载比力诊断与静止/悬停复核**：
   - 节点以只读诊断方式订阅 `/fmu/out/sensor_combined`，按 `timestamp + accelerometer_timestamp_relative` 计算加速度采样时刻并记录 FRD 比力与积分窗；维持位置 ESO 速度输入公式不变，该通道断流或异常仅置 `imu_valid=false`，绝不触发安全门故障或观测器失效。
   - 对 T10 定版数据同时复核地面静止段与水平悬停段：静止段 FRD 比力中位数 `[-0.0003, +0.0005, -9.7944]` m/s²，悬停段中位数 `[-0.0014, +0.0004, -9.8004]` m/s²，`accelerometer_integral_dt` 中位数 4.0 ms，样本零回退、零削顶。详见 [uorb_contract.md](uorb_contract.md) 与 [m5_t10_report.md](m5_t10_report.md)。
4. **T10／T11 定版证据归档与干净检出复算**：
   - 归档 [docs/evidence/t10/](evidence/t10/manifest.json)（含 `x500-t10.tar.gz`、标准 x500 SDF 模型快照及 `metrics.json`）与 [docs/evidence/t11/](evidence/t11/metrics.json)（含 `x500-t11-nominal.tar.gz`、`x500-t11-mass-bias.tar.gz`），支持在无外部 PX4 仓库的干净检出中独立解压复算全部已发布指标。修复前 T12/T13 归档保留在 `docs/evidence/t12`、`docs/evidence/t13`，阶段 6 重飞使用独立新目录归档。

## 复验与回滚

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 colcon build --base-paths src --cmake-clean-first
source install/setup.bash
PYTHONNOUSERSITE=1 colcon test --base-paths src
colcon test-result --verbose
PYTHONNOUSERSITE=1 python3 -m pytest -q test/pregme

d=$(mktemp -d)
mkdir -p "$d/t10" "$d/t11_nom" "$d/t11_mb"
tar xzf docs/evidence/t10/x500-t10.tar.gz -C "$d/t10"
PYTHONNOUSERSITE=1 python3 tools/analyze_x500_t10.py --recording "$d/t10" --output "$d/t10/recheck.json"
tar xzf docs/evidence/t11/x500-t11-nominal.tar.gz -C "$d/t11_nom"
tar xzf docs/evidence/t11/x500-t11-mass-bias.tar.gz -C "$d/t11_mb"
PYTHONNOUSERSITE=1 python3 tools/analyze_x500_t11.py "$d/t11_nom"
PYTHONNOUSERSITE=1 python3 tools/analyze_x500_t11.py "$d/t11_mb"
```

- **失败路径检查**：配置哈希篡改由 `config_contract` 与节点启动校验拦截；候选方程漂移或模式 1 误置 `sent=true` 由 `analyze_full_trace.verify_full_trace_v2` 拒绝；`sensor_combined` 断流与无参考隔离由 `test_node_safety.py` 拦截；模式 3 状态 ESO 时间戳与逐拍重建由 `test_mode3_diagnostics.py` 拦截。
- **回滚方式**：检出 `16e150b` 并执行 `colcon build --base-paths src --cmake-clean-first`；既有 `.msg` 未改，历史证据与回放脚本兼容不受影响。完整 T12/T13 重飞与 G5 门禁留在阶段 6 关闭。
