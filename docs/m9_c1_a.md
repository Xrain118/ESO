# M9-C1-A · PX4 v1.18.0 与 ESO 八路只读接口

2026-12-16，软件验证通过。范围为 WSL Ubuntu 主机编译、目标板固件生成、主机端序列化和本机 ROS 2 通信。未刷写、未连接硬件、未运行真实 Client/Agent 链路，未部署鲁班猫。C1-B、正式 T14 和 G6 均未完成。

## 基线与产物

- ESO 基线为 `a74384f`，当前开发分支为 `codex/m9-c1-a-dds`。原机载分支保持 `9ca81f9`。未修改论文控制律或 ESO 算法。更新了研发分支的导出白名单，在临时仓库中检查精简导出并独立编译四包，见[构建记录](evidence/m9_c1_a_20261216/clean-export.log)。
- PX4 候选固件来自 `935addf1d6bec6e955b155494a52e7eb4b750eb3`，CUAV 板号 7001。现有 HIL 板级开关保留，另加五路 DDS 发布。两个补丁在干净基线文件上核对了正向、反向应用及生成文件一致性。没有迁移 T11/T12 的仲裁逻辑。
- 本机归档目录为 `~/px4-hil-artifacts/m9-c1-a-20261213`，日期为开始构建日。根目录的旧版固件是备份。**新版只取 candidate 子目录**的 `cuav_fmu-v6x-v1.18.0-c1-hil.px4`、ELF 和 `px4_msgs-935addf-src.tar.gz`。[固件校验值](evidence/m9_c1_a_20261216/firmware.sha256) · [消息源码校验值](evidence/m9_c1_a_20261216/px4_msgs.sha256)
- [编译日志](evidence/m9_c1_a_20261216/firmware-build.log)记录 Flash 为 1,954,744 / 1,966,080 字节，增加 1,848 字节，余量 11,336 字节。补丁未删减任何固件模块。另行评估后续仲裁补丁的容量。

## 接口与时序

所有名称带 `/fmu/out/` 前缀。频率上限按生成的 DDS 发布间隔计算。注入频率是测试输入，真实飞控的发布率和链路延迟均待测。

| 话题 | DDS 上限 Hz | 注入 Hz | 观测超时 ms | 排序字段 |
|---|---:|---:|---:|---|
| vehicle_local_position_v1 | 50 | 50 | 200 | timestamp_sample |
| vehicle_attitude | 50 | 50 | 200 | timestamp_sample |
| vehicle_angular_velocity | 100 | 100 | 200 | timestamp_sample |
| vehicle_status_v4 | 5 | 2 | 750 | timestamp |
| control_allocator_status | 50 | 50 | 250 | timestamp |
| vehicle_local_position_setpoint | 50 | 50 | 200 | timestamp |
| vehicle_thrust_setpoint | 100 | 100 | 200 | timestamp_sample |
| vehicle_torque_setpoint | 100 | 100 | 200 | timestamp_sample |

- 位置与速度保持 NED，姿态四元数为 FRD 到 NED 的 wxyz，角速度单位为 rad/s，推力和力矩为 FRD 归一化值。时间戳为微秒，接收间隔使用主机单调时钟。固件的时间偏移映射仍需在真实链路验证。
- `Commander.cpp` 稳态每 500 ms 更新一次状态，状态改变时可以提前发布。C1 为模式 0 预留 250 ms 调度与通信余量，采用 750 ms 开发值。旧版、影子及主动模式未使用这一覆盖。模式 0 的基础健康位只包含前五路，检测工具独立检查全部八路。
- `ControlAllocatorStatus` 虽然无版本后缀，布局已有变化。C1 还检查 `motor_stop_mask` 和 `actuator_group_preflight_check_active`。CMake 逐文件计算八路 .msg 的 SHA-256，按表序拼接摘要再哈希，限用已验证的两套定义。注释变动也会触发重审。启动文件复核安装清单，自动选择匹配的 YAML。不要把两套环境叠加到同一终端或复用构建缓存。
- C1 编译版本只允许模式 0，禁止开启输出、SITL 许可及仿真时钟。未建立用于控制接管的 VehicleControlMode 和着陆状态订阅，未创建飞控控制发布者。原 v1.16.2 的控制功能仅在其独立环境验证。
- 八路按发布上限合计 29,515 B/s 纯 CDR 载荷。UART 8N1 对应约 295,150 bit/s，尚未计入 XRCE 封装、其他主题、反向流量和重传。实际链路选型须留余量并实测。高频诊断的时间戳回显受 50 Hz 状态发布限速，不能把回显数当作输入丢包率。

## 验证结果

| 验证 | 结果及证据 |
|---|---|
| 接口导出 | 直接采用对应固件的 260 个 msg 和 1 个 srv，安装后 261 个文件逐字节校验通过。[构建](evidence/m9_c1_a_20261216/msgs-build.log) |
| 编码兼容 | 主机编译目标板生成的 uORB CDR 写入函数，注入 5,000 µs 时间偏移，ROS 2 解码后逐字段核对，8/8 路、168 个标量通过。校验固件解包载荷与 .bin 一致。[结果](evidence/m9_c1_a_20261216/wire.json) |
| 本地 ROS 2 | 4 秒健康窗口 8/8，200 条状态均健康，未观测到飞控指令。拒绝 8 个错误启动配置和 4 次热更。识别角速度断流、飞控状态断流、两项分配器异常、非有限参考、角速度样本回退。[注入结果](evidence/m9_c1_a_20261216/injection.json) |
| 反例 | 空数据域检测 0/8，退出码 1。v1.18 安装空间混入旧版消息时启动检查退出码 1。[空域报告](evidence/m9_c1_a_20261216/no-publishers.json) |
| 两套独立构建 | 四包均成功。[v1.18 只读测试 72 项](evidence/m9_c1_a_20261216/v118.log) · [v1.16 测试 78 项](evidence/m9_c1_a_20261216/v116.log) · [Python 164 项](evidence/m9_c1_a_20261216/pytest.log)。两套测试含公共用例，数量不累加。 |
| 既有仿真回归 | [T12 18 场](evidence/m9_c1_a_20261216/t12.log)和 [G5 20 场](evidence/m9_c1_a_20261216/g5.log)历史归档独立复算一致。G5 使用冻结的分析器。未重新采集 Gazebo 飞行矩阵，未给新固件授予 G5/G6 结论。 |

[调试记录](evidence/m9_c1_a_20261216/diagnostics.log)保留了两次失败类型。Humble 的 QoS 检查返回元组，检测工具已修正。旧版 Mode 3 合成测试曾触发仿真时钟保护，额外五次诊断中复现一次。测试端改为等待节点回显当前仿真时间后再发送该拍输入，未改保护阈值。[连续五次通过](evidence/m9_c1_a_20261216/clock-repeat.log)后又完成整套回归。

## 重现软件验证

已构建的 v1.18 消息环境位于 `~/px4_ros2_ws_v118`，两个独立 ESO 构建位于归档目录的 `v118` 和 `v116`。以下示例供在独立、干净的目录中重建，原工作区已经应用补丁，无需二次应用。

在已准备好工具链和子模块的全新 PX4 v1.18.0 源码树中执行下列命令，仅生成固件。

```bash
export E=~/ESO-simple-quadcopter
git apply "$E/patches/px4-v1.18.0-cuav-hil.patch"
git apply "$E/patches/px4-v1.18.0-c1-dds.patch"
source ~/.venvs/px4-v1.18-hil/bin/activate
make -j8 cuav_fmu-v6x_default
```

另开未加载其他 ROS 工作区的终端。模板版本为 `392e831c1f659429ca83902e66820d7094591410`，只取包元数据、许可证和 CMake。脚本拒绝覆盖已有消息包。

```bash
set -eo pipefail
E=~/ESO-simple-quadcopter
P=~/PX4-Autopilot-v1.18.0-hil
T=$(mktemp -d)
source /opt/ros/humble/setup.bash
bash "$E/tools/m9/prepare_px4_msgs.sh" "$P" ~/px4_ros2_ws/src/px4_msgs "$T/msgs"
cd "$T/msgs"
MAKEFLAGS=-j8 colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
mkdir "$T/eso"
cd "$T/eso"
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=94
colcon build --base-paths "$E/src" --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --base-paths "$E/src" --return-code-on-test-failure
colcon test-result --verbose
python3 "$E/tools/m9/verify_c1_wire.py" "$P/build/cuav_fmu-v6x_default"
```

## 鲁班猫接入前的准备

1. 确认架构、Ubuntu/ROS 2 版本、可用存储、DDS 域、链路与 Agent 版本。当前产物为 WSL 主机构建，鲁班猫需要本机重新编译。保留旧工作区，校验消息源码包，在空目录解包并从源码构建。将来发布研发提交后再执行机载分支导出，当前服务模板仍指向旧工作区。
2. 先运行上述本地隔离测试。不要在真实飞控所在的 ROS 域运行注入测试。关联硬件与真实链路前需单独安排 C1-B。
3. C1-B 使用 [只读探针](../tools/check_px4_dds_inputs.py) 的 `--seconds 10 --warmup 3 --json report.json` 记录当前域。它不发布测试输入，也不切换模式。输出统计覆盖所有来源，检测到其他客户端指令时也会拒绝通过，具体来源应结合 ROS 图复核。
4. 对尚未产生参考或原生控制量的工况，分别记录无发布者、已有发布者无样本、数值无效和超时。单靠 ROS 图无法判断上游未生成还是链路丢失，应对照飞控日志。NaN 参考可表示某轴未受控，该窗口不能判为八路全部有效。开发探针通过只表明该窗口符合观测条件。
