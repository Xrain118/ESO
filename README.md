# ESO 机载 PreGME 控制工作区

本分支 `codex/simple-quadcopter` 用于研发，保留完整源码、说明文档、测试、实验结果和离线分析。机载电脑使用精简的 [codex/onboard 分支](https://github.com/Xrain118/ESO/tree/codex/onboard)，两者的发布流程见[双分支维护说明](docs/branch_workflow.md)。大型录包保存在仓库外，见[归档索引](docs/artifacts.md)。

ESO 是部署在固定桨轴 X 构型四旋翼无人机机载电脑上的 ROS 2 Humble 工程。这里维护 PreGME 数学核心、PX4 ROS 2 接口、运行模式、安全降级、实机配置和离线分析工具。本分支先在欠驱动四旋翼空中机械臂平台上复现论文方法，再进入真实无人机验证。

Gazebo、URDF/Xacro、PX4 SITL、仿真场景和仿真验收位于外部仓库 `/home/ubuntu/Dragonfly`。ESO 不依赖该仓库，也不订阅 Gazebo 真值。外部仿真仓库可以在构建后加载 ESO 的安装空间，用同一个控制节点完成仿真验证。

## 代码边界

| 目录 | 职责 |
|---|---|
| `src/pregme_core` | 无 ROS 依赖的 C++17 数学接口、状态和安全门控 |
| `src/pregme_control` | 机载 ROS 2 节点、PX4 输入、模式管理和控制输出 |
| `src/eso_interfaces` | PreGME 状态和安全事件消息 |
| `src/eso_bringup` | 机载启动文件和参数入口 |
| `config` | 论文参数、机载默认参数和参数说明 |
| `tools` | 公式参考、黄金数据、日志分析和绘图；不参与闭环 |
| `docs` | 架构、PX4 接口、硬件事实和推进规划 |

模式 3 发布 PX4 推力和力矩设定值。模式 2 在单独话题发布归一化补偿增量。ESO 不创建 `actuator_motors` 或 `actuator_servos` 发布者；PX4 使用标准多旋翼控制分配，将机体 Z 轴总推力和三轴力矩分配到四路电机。平台不能独立产生机体系 X/Y 向力，水平运动必须通过改变姿态实现。

## 当前实现状态

M2 已完成论文公式的 Python 参考复现。机载 C++ 完整控制模式由 PreGME 输出归一化推力和力矩，PX4 保留标准电机分配。模式 3 使用独立的 x500 SITL 参数和内置轨迹，启动默认仍为模式 0、控制输出关闭。模式 2 通过 x500 SITL 专用仲裁补丁叠加限幅 ESO 补偿，专用配置也从模式 0、输出关闭启动。详见 [M6／T11 验收](docs/m6_t11_report.md)。模式 3 的四环关闭、同拍分配和故障回退已完成七场 x500 SITL 验收。[报告与可回放录包](docs/m7_t12_report.md)。

2026-11-28，G5 按预先冻结的力矩响应合同 v2.0.0 完成全新四模式二十场配对矩阵：v2 20/20、旧 v1 对照 20/20、44/44 力矩事件及全部安全检查通过，独立归档复算一致，G5 已记录为 `PASS_CLOSED`，可进入 M9 HIL／无桨验证。Python 164 项、ROS/C++ 77 项回归通过，控制源码不变，T12 18 场证据继续有效。[最新 G5 报告与证据](docs/g5_v2_report.md) · [版本化合同](docs/g5_torque_response_v2.md)。[阶段 6 历史 19/20](docs/stage6_g5_report.md)及[更早 T13 报告](docs/m8_t13_report.md)原样保留。

M9 准备方案已建立：[HIL／实机适配差距与实施顺序](docs/m9_hil_readiness_plan.md) · [T14 验收方案](docs/t14_acceptance_plan.md) · [需要补齐的硬件信息](docs/m9_hardware_information.md)。目前仅完成方案与源码审查，尚未实施目标板适配或执行 T14，G6 未通过；正式试验前须冻结硬件、标定与验收预算。

位置通道已在 M2 按论文参数完成数值参考实现；姿态通道因论文未给惯量，使用带强制水印的合成夹具做结构、符号和量纲验证。占位参数默认禁止进入模式 2/3，仅在显式许可且仿真时钟证明成立的 SITL 中放行。
M4 的模式 1 已接入位置与姿态 ESO，按各自 PX4 样本时间更新，并在状态主题发布创新和扰动估计。模式 1 仅观测，x500 影子配置与测量结果见 [M4 验收](docs/m4_shadow_report.md)。


## 构建

大型实验录包、运行二进制和旧日志备份已迁到仓库外，当前版本不再使用 Git LFS 跟踪这些归档。构建无需下载录包；回放证据前按[归档索引与恢复方法](docs/artifacts.md)取回所需文件，并核验 SHA-256。当前存储为本机目录，尚无共享下载地址。

[仿真图像精选](docs/simulation_gallery.md) · [工程清理记录与旧日志恢复方法](docs/maintenance/cleanup_20261128/README.md)。`build/`、`install/` 与展开日志均为本地生成物，清理后按以下步骤重建。

```bash
cd /home/ubuntu/ESO-simple-quadcopter
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws/install/setup.bash
colcon build --symlink-install
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

## 机载启动

```bash
source /home/ubuntu/ESO-simple-quadcopter/install/setup.bash
ros2 launch eso_bringup onboard.launch.py
```

默认参数是模式 0（PX4 原生）和控制输出关闭。启动前应阅读 [软件架构](软件架构.md)、[公式追踪](docs/formula_traceability.md)、[uORB/DDS 契约](docs/uorb_contract.md)、[参数字典](docs/parameter_dictionary.md)和[硬件平台说明](docs/hardware_platform.md)。
