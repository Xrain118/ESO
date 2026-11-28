# ESO 机载 PreGME 控制工作区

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

阶段 6 已完成 T12 18/18、定位八场 8/8 和独立正式 T13 二十场重跑；正式 T13 19/20 通过全部检查，G5 未通过，保持未关闭。 [阶段 6 评审、曲线与完整证据](docs/stage6_g5_report.md)。[修复前历史 T13 报告](docs/m8_t13_report.md)保留。

位置通道将在 M2 按论文参数完成数值参考实现；姿态通道因论文未给惯量，先使用带强制水印的合成夹具做结构、符号和量纲验证。占位参数默认禁止进入模式 2/3，仅在显式许可且仿真时钟证明成立的 SITL 中保留未来放行路径。
M4 的模式 1 已接入位置与姿态 ESO，按各自 PX4 样本时间更新，并在状态主题发布创新和扰动估计。模式 1 仅观测，x500 影子配置与测量结果见 [M4 验收](docs/m4_shadow_report.md)。


## 构建

新增仿真证据压缩包通过 Git LFS 保存。首次克隆或在另一台电脑回放证据前，安装 Git LFS，并在仓库内执行 `git lfs install` 和 `git lfs pull`，否则压缩包可能只是指针文件。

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
