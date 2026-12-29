# ESO 机载部署工程

此分支只包含机载电脑编译、安装和启动需要的内容。完整源码研发、文档、测试、日志摘要、实验结果及离线分析工具见 [研发分支](https://github.com/Xrain118/ESO/tree/codex/simple-quadcopter)。大型录包的本机位置、校验值和恢复方法见研发分支的 `docs/artifacts.md`；目前没有共享下载地址。

本版本导出自研发提交 [`54c5feb57b4eac8a6cd30ebdf029369d510fef39`](https://github.com/Xrain118/ESO/commit/54c5feb57b4eac8a6cd30ebdf029369d510fef39)。部署分支保持独立历史，禁止直接合并整个研发分支。

## 内容

- `src/pregme_core`：C++17 控制数学核心与安全门控。
- `src/pregme_control`：ROS 2 节点与 PX4 接口。
- `src/eso_interfaces`：消息定义。
- `src/eso_bringup`：启动入口和 systemd 服务模板。
- `config/onboard_default.yaml` 用于旧版消息基线。
- `config/px4_v118_readonly.yaml` 用于 PX4 v1.18.0 C1，只接受模式 0 且控制输出关闭。使用单独构建的 v1.18 消息环境，C2-J 启动时校验八路业务消息和 `TimesyncStatus` 共九项摘要。旧版单独构建，校验八项。

## 从新目录验证 v1.18 构建

使用 Ubuntu 22.04、ROS 2 Humble、C++17、Eigen3、colcon 和已构建的 v1.18 消息工作区。保留现有安装，在干净终端中验证。以下命令只检查启动参数，不启动节点。

```bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws_v118/install/local_setup.bash
git clone --single-branch --branch codex/onboard https://github.com/Xrain118/ESO.git ~/ESO-onboard-check
cd ~/ESO-onboard-check
MAKEFLAGS=-j3 colcon build --base-paths src --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
ros2 launch eso_bringup onboard.launch.py --show-args | grep px4_v118_readonly.yaml
```

## 鲁班猫 4 的 M0 服务配置

[封板记录](https://github.com/Xrain118/ESO/blob/54c5feb57b4eac8a6cd30ebdf029369d510fef39/docs/m9_c2_k_m0_seal.md)对应 Mode 0、控制输出关闭。仓库保留以下文件供比对。构建只把它们放入包的共享目录，不修改系统服务、启动分区或现有二进制。

- [Agent 单元](src/eso_bringup/deploy/eso-xrce-agent.service)使用 `/dev/ttyS0`、1500000 bit/s、域 95。保留唯一的串口持有者。
- [ESO 主单元](src/eso_bringup/deploy/eso-onboard.service)必须搭配 [v1.18 覆盖文件](src/eso_bringup/deploy/eso-onboard.service.d/v118.conf)。生效工作区为 `/home/cat/ESO-onboard-v118`，仅使用本机 Fast DDS。请勿单独启用主单元或旧版 `eso-pregme.service`。
- [UART0 DMA 覆盖源码](src/eso_bringup/deploy/rk3588-lubancat-uart0-dma-names-overlay.dts)对应封板设备树覆盖文件。系统镜像、飞控固件、Agent 和 PX4 消息工作区独立管理。

## M9-E0 手动录包

封板机为鲁班猫 4、cat、Ubuntu 22.04、Humble、域 95、本机 Fast DDS、UART0 DMA **1500000**。保留现有 Agent 和 ESO 的开机启动及验证二进制。上面的构建示例不用于本次升级。仅在授权无桨、动力和执行器物理断开的维护窗核对配置、权限、软件摘要和剩余空间后独立安装。以下命令从本工程根目录执行。

```bash
python3 tools/flight_ops/install.py --dry-run
sudo /usr/bin/python3 -I tools/flight_ops/install.py --apply
cd /opt/eso-flight/current
python3 tools/flight_ops/install.py --board-check
./flight_start.sh
./flight_status.sh
# 保持供电，结束记录时才执行以下命令
./flight_stop.sh
./flight_check.sh
```

静态系统服务由人工启动，停录会等待关包并复核最新会话。掉线后可以重登继续查询，故障或断电后须人工复核再开新会话。数据默认位于 `/home/cat/flight_data`，禁止覆盖原件。停录后使用 `python3 tools/flight_ops/export.py 会话目录 新的导出目录`，在主机上加 `--verify 导出目录` 校验传输。无桨验收、故障保全、回退及分析流程详见[研发版操作手册](https://github.com/Xrain118/ESO/blob/54c5feb57b4eac8a6cd30ebdf029369d510fef39/docs/m9_e0/operations.md)。

## 更新规则

控制代码在研发分支修改并验证，再使用其中的 `tools/export_onboard.py` 导出。导出工具只同步机载白名单，并记录来源提交；不会自动提交或推送。保留清单 `tools/flight_ops/files.txt` 中列明的录包生产文件和四个入口。不要向此分支加入其他工具、`docs/`、测试、仿真配置、日志、录包或构建产物。`.gitignore` 默认忽略白名单以外的根目录内容；不要使用 `git add -f` 绕过。
