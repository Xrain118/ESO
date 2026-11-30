# ESO 机载部署工程

此分支只包含机载电脑编译、安装和启动需要的内容。完整源码研发、文档、测试、日志摘要、实验结果及离线分析工具见 [研发分支](https://github.com/Xrain118/ESO/tree/codex/simple-quadcopter)。大型录包的本机位置、校验值和恢复方法见研发分支的 `docs/artifacts.md`；目前没有共享下载地址。

本版本导出自研发提交 [`a74384fab908635cebf168765cf49620a139f316`](https://github.com/Xrain118/ESO/commit/a74384fab908635cebf168765cf49620a139f316)。部署分支保持独立历史，禁止直接合并整个研发分支。

## 内容

- `src/pregme_core`：C++17 控制数学核心与安全门控。
- `src/pregme_control`：ROS 2 节点与 PX4 接口。
- `src/eso_interfaces`：消息定义。
- `src/eso_bringup`：启动入口和 systemd 服务模板。
- `config/onboard_default.yaml`：机载默认配置。

## 编译与启动

环境前提：Ubuntu 22.04、ROS 2 Humble、C++17 编译器、Eigen3、colcon，以及与飞控固件消息版本匹配且已构建的 `px4_msgs` 工作区。以下示例假定后者位于 `~/px4_ros2_ws`。

```bash
git clone --single-branch --depth 1 --branch codex/onboard https://github.com/Xrain118/ESO.git ~/ESO
cd ~/ESO
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
colcon build --base-paths src --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch eso_bringup onboard.launch.py
```

部署分支不包含测试数据与仿真配置，默认关闭测试构建；测试在研发分支运行。通过以下方式选择经过硬件标定的独立参数文件：

```bash
ros2 launch eso_bringup onboard.launch.py config:=/absolute/path/to/calibrated.yaml
```

默认保持 `mode: 0`、`enable_control_output: false`，启动不会自动开启控制输出。工程精简与编译通过不代表已完成目标硬件适配或 HIL／无桨验收；现有飞控消息桥接、标定和控制准入要求仍适用。

`src/eso_bringup/deploy/eso-pregme.service` 是服务模板，其中用户、工作区绝对路径和 `ROS_DOMAIN_ID` 需要按机载电脑配置后再安装。Micro XRCE-DDS Agent、PX4 固件及其消息桥接须单独部署，未打包进本工程。

## 更新规则

控制代码在研发分支修改并验证，再使用其中的 `tools/export_onboard.py` 导出。导出工具只同步机载白名单，并记录来源提交；不会自动提交或推送。不要向此分支加入 `docs/`、`tools/`、测试、仿真配置、日志、录包或构建产物。`.gitignore` 默认忽略白名单以外的根目录内容；不要使用 `git add -f` 绕过。
