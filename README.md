# ESO 机载部署工程

本分支提供四个 ROS 2 包和两份配置。PX4 v1.18.0 C1 版本只允许模式 0，禁止控制输出、仿真时钟和 SITL 占位参数。它订阅飞控数据并发布 ESO 诊断状态。真实飞控链路和闭环控制需要单独验证。

| 消息环境 | 启动配置 | 适用范围 |
|---|---|---|
| PX4 v1.18.0 C1 | [px4_v118_readonly.yaml](config/px4_v118_readonly.yaml) | 新版只读验证 |
| px4_msgs v1.16.2 | [onboard_default.yaml](config/onboard_default.yaml) | 保留旧版功能，单独构建和运行 |

编译时按八份消息定义的 SHA-256 选择接口，启动时再次校验 `px4_inputs.sha256`。v1.18 使用 `vehicle_local_position_v1` 和 `vehicle_status_v4`，同名的 `control_allocator_status` 也有字段变化。稳定状态下飞控状态消息约每 500 ms 更新一次，C1 对该路采用 750 ms 超时。

## 准备 v1.18 消息

环境为 Ubuntu 22.04、ROS 2 Humble、C++17、Eigen3、colcon 和 Git。以下命令仅用于新工作区。保留旧目录，在没有加载其他 ROS 工作区的 Bash 终端中执行。已有匹配的 v1.18 消息工作区时可直接进入下一节。

使用 [PX4 固件源树](https://github.com/PX4/PX4-Autopilot/tree/935addf1d6bec6e955b155494a52e7eb4b750eb3) 中的消息和服务定义。[px4_msgs 模板](https://github.com/PX4/px4_msgs/tree/392e831c1f659429ca83902e66820d7094591410) 只提供构建文件与许可证。将下方前两个路径替换为含对应提交的本地仓库路径。

```bash
set -eo pipefail
P=$HOME/PX4-Autopilot
M=$HOME/px4_msgs
PX=935addf1d6bec6e955b155494a52e7eb4b750eb3
TM=392e831c1f659429ca83902e66820d7094591410
W=$HOME/px4_ros2_ws_v118
mkdir "$W"
target="$W/src/px4_msgs"
mkdir -p "$target"/{msg,srv}
git -C "$M" archive "$TM" CMakeLists.txt package.xml LICENSE | tar -xf - -C "$target"
for kind in msg srv; do
  git -C "$P" ls-tree -r --name-only "$PX" -- "$kind" |
    grep -E "^$kind/(versioned/)?[^/]+[.]$kind$" |
    while read -r path; do
      dest="$target/$kind/${path##*/}"
      test ! -e "$dest"
      git -C "$P" show "$PX:$path" > "$dest"
    done
done
cd "$W"
(cd "$target" && sha256sum msg/*.msg srv/*.srv | LC_ALL=C sort -k2) > interfaces.sha256
echo '3e746951f8deff93c61d10250d3fd8a32c19b7a48512caa73e9eb5424e494dc2  interfaces.sha256' | sha256sum -c -
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j5 colcon build --base-paths src --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
(cd install/px4_msgs/share/px4_msgs && sha256sum -c "$W/interfaces.sha256" --quiet)
```

## 编译四包并在本机验证

使用干净终端，仅依次加载 Humble、v1.18 消息和本工作区。域 94 与本机回环用于隔离测试。若旧服务正在运行，让它留在原域。

```bash
set -eo pipefail
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws_v118/install/local_setup.bash
git clone --single-branch --branch codex/onboard https://github.com/Xrain118/ESO.git ~/ESO-onboard-v118
cd ~/ESO-onboard-v118
MAKEFLAGS=-j3 colcon build --base-paths src --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
grep -F 'PX4 v1.18 C1 read-only: ON' log/latest_build/pregme_control/stdout.log
source install/local_setup.bash
ros2 launch eso_bringup onboard.launch.py --show-args | grep px4_v118_readonly.yaml
ros2 launch eso_bringup onboard.launch.py
```

在另一个干净终端中设置相同的环境并检查节点。

```bash
export ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws_v118/install/local_setup.bash
source ~/ESO-onboard-v118/install/local_setup.bash
ros2 node list --no-daemon --spin-time 3
ros2 node info /pregme_control
ros2 topic echo /eso/pregme/status --once
```

应有唯一的 `/pregme_control`，没有该节点创建的 `/fmu/in/*` 发布端。未接飞控时应持续看到状态，`input_valid` 和 `output_enabled` 均为 false。若发现异常，先比对进程和探针的域、回环设置、RMW 与启动前后的网卡地址。

## 部署边界

- 在启动终端按 Ctrl+C 退出本机验证。旧版工作区、构建缓存和服务独立保留。
- [旧服务模板](src/eso_bringup/deploy/eso-pregme.service) 中的用户、域和路径用于早期环境，不能直接用于这套 v1.18 部署。
- Micro XRCE-DDS Agent、PX4 固件、消息工作区、研发测试和日志均独立存放。连接真实数据链前需要确认独立的串口、DDS 域和工作区，并避免新旧节点同域。
- 板载源码基于 [研发基线 a74384f](https://github.com/Xrain118/ESO/commit/a74384fab908635cebf168765cf49620a139f316) 及 M9-C1 适配。导出来源为本地源码快照 `43f0e4fc88f2a92eae4e0004376fc8b688edb49a`。更新时使用研发工程的 `tools/export_onboard.py` 导出机载文件，保持独立提交历史。
