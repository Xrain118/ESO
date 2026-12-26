# ESO 机载 PreGME 控制工作区

ESO 是部署在 Dragonfly 无人机机载电脑上的 ROS 2 Humble 工程。这里维护 PreGME 数学核心、PX4 ROS 2 接口、运行模式、安全降级、实机配置和离线分析工具。

Gazebo、URDF/Xacro、PX4 SITL、仿真场景和仿真验收位于 `/home/ubuntu/Dragonfly`。ESO 不依赖 Dragonfly，也不订阅 Gazebo 真值。Dragonfly 可以在构建后加载 ESO 的安装空间，用同一个控制节点完成仿真验证。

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

生产控制只允许发布 PX4 合力和力矩设定值。ESO 不创建 `actuator_motors` 或 `actuator_servos` 发布者，六电机六倾转分配由 PX4 负责。远端仿真使用 `ControlAllocationDragonfly`，实飞固件的具体实现待核对。

## 版本和运行边界

迁移以远端四个提交为依据，详见[版本、日志回放和待核验项](docs/dragonfly_migration.md)。

| 用途 | 远端版本 | 本地行为 |
|---|---|---|
| 机载默认分支 | [ESO codex/onboard · f744eb5](https://github.com/Xrain118/ESO/tree/f744eb535e03939c9b10f5535e569be70004ec6f) | PX4 v1.18.0 C1，仅模式 0。禁止控制输出、仿真时钟和占位参数，不创建飞控输入发布器 |
| 四旋翼研究基线 | [ESO codex/simple-quadcopter · a74384f](https://github.com/Xrain118/ESO/tree/a74384fab908635cebf168765cf49620a139f316) | 迁入参考、黄金向量、C++ 变增益 ESO 与连续控制律。保留 v2 姿态参考运动学 |
| Dragonfly 接口基线 | [ESO main · 4b746d0](https://github.com/Xrain118/ESO/tree/4b746d03440f21df300fb151b7161780aada6186) | 在 M1 已冻结的公式与接口上开发。保留输入有效性、时序和控制输出门控 |
| 三组双轴倾转仿真 | [Dragonfly main · 8a272e6](https://github.com/Xrain118/Dragonfly/tree/8a272e61b05e95f82e57468e46fb77cfe6c01432) | PX4 v1.16.2，默认模式 0。显式选择仿真配置才运行模式 1 双路 ESO。远端原矢量补丁需[补齐角速度导出](patches/README.md) |

[六轴控制候选](docs/dragonfly_direct_control.md)按独立姿态参考计算机体三轴力和质心力矩，保留横向分量。有限补偿和六轴候选仅供离线计算。节点中的 `pregme::algorithm_ready()` 保持 `false`，模式 2、3 不能取得控制权。详见[分配方程及限幅回代](docs/dragonfly_allocation.md)与[样机数据](docs/hardware_platform.md)。

**大横滚能力按构型区分。** 报告样机实飞记录了 301.46° 的连续展开横滚跨度，桌面原版的静态解能覆盖该区间。远端 v1.16.2 仿真采用另一套倾转几何和姿态参考，无法复现其中的倒飞支撑。详见[大横滚核对](docs/dragonfly_allocation.md#33-大横滚的支撑方向)与[实飞版本核验顺序](docs/dragonfly_migration.md#进入下一阶段)。

## WSL 构建与测试

需要 ROS 2 Humble、Eigen3、yaml-cpp、OpenSSL、colcon 及对应版本的 px4_msgs。每段使用独立的干净 Bash 终端，工作区不交叉加载。消息版本由八个输入文件的 SHA-256 联合识别。启动文件再次校验加载的消息包。

### PX4 v1.18.0 C1 只读

使用[机载分支准备的消息包](https://github.com/Xrain118/ESO/blob/f744eb535e03939c9b10f5535e569be70004ec6f/README.md)，在独立目录构建。启动参数应指向 `px4_v118_readonly.yaml`。

```bash
cd /home/ubuntu/ESO
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=149
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws_v118/install/local_setup.bash
colcon --log-base log/v118 build --base-paths src --build-base build/v118 --install-base build/v118_install --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source build/v118_install/local_setup.bash
ros2 launch eso_bringup onboard.launch.py --show-args
colcon --log-base log/v118 test --base-paths src --build-base build/v118 --install-base build/v118_install --return-code-on-test-failure
colcon test-result --test-result-base build/v118 --verbose
```

### PX4 v1.16.2 Dragonfly 仿真

```bash
cd /home/ubuntu/ESO
export PYTHONNOUSERSITE=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=148
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws/install/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch eso_bringup onboard.launch.py --show-args
colcon test --base-paths src --return-code-on-test-failure
for pkg in pregme_control pregme_core; do colcon test-result --test-result-base "build/$pkg" --verbose; done
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest -q test
python3 tools/verify_dragonfly_allocation.py --case all
```

默认使用 `onboard_default.yaml`。仅当同一测试域已有匹配的 Dragonfly 仿真、八路 PX4 输入和仿真时钟时，显式启动影子模式。日志回放工具自行启动节点，无需同时启动下方命令。

```bash
ros2 launch eso_bringup onboard.launch.py config:="$PWD/config/shadow_dragonfly_sitl.yaml"
```

[公式追踪](docs/formula_traceability.md) · [uORB/DDS 契约](docs/uorb_contract.md) · [参数字典](docs/parameter_dictionary.md) · [测试矩阵](docs/test_matrix.md) · [离线工具](tools/README.md)
