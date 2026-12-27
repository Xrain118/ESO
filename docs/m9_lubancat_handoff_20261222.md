# 鲁班猫接入 PX4 原生 HIL · M9-C1-B 新对话交接

2026-12-22，Asia/Shanghai。板上及 Windows 时钟均显示同一日期。此次为环境与程序检查，无飞行操作。

## 给下一位助手的第一条任务

我已在 CUAV FMU v6X 刷入 PX4 v1.18.0 的 C1 DDS 候选固件，原生 jMAVSim HIL 回归已完成。鲁班猫已能启动旧版 ESO，但其消息及部署链路尚不兼容。下一步先准备 **M9-C1-B 鲁班猫 v1.18 模式 0 隔离部署与八路只读验证**。先读本文和 `docs/m9_c1_a.md`，复核 COM9、旧服务和当前工作区。先解决板上工作区和 ROS 2 发现，再安排 Agent 和飞控数据链。先保留现有启动环境和回退路径。不要把本次检查授权当作安装、切换服务、改启动项、改飞控参数、刷机、解锁或控制接管的授权。遇到用户已给出的新授权按其范围执行。

**判断**　现状可启动旧程序，不能据此进行 v1.18 八路 HIL 联调或 ESO 闭环控制。v1.18 C1 的目标仅为接收与诊断。C1-B、影子与主动控制验证、正式 T14 和 G6 均未通过。本次没有修改飞控、板端配置、服务或 E 盘工程，没有新增飞行。

## 1　在线检查结果

| 项目 | 2026-12-22 实测 |
|---|---|
| 电脑串口 | CH340，COM9，1,500,000 baud，8N1，无流控。对应板端 `/dev/ttyFIQ0`，已有 cat 用户的调试终端。退出了原先 systemctl 状态分页，结束时仍为 shell，已释放电脑串口。下次先核实端口和提示符。 |
| 板卡 | Embedfire LubanCat-4 V1，aarch64，Linux 6.1.84，Ubuntu 22.04.5 LTS。7.7 GiB RAM，/home 可用约 44 GiB。ROS 2 Humble，Fast DDS，G++、Eigen、CMake、colcon、PyYAML 均可见。 |
| 服务 | `/etc/systemd/system/eso-onboard.service`，User=cat，enabled、active/running、NRestarts=0。启动时间 14:26:00，ROS launch PID 1154，子进程 1393。服务启用及本次进程已核实，未重启验证下次上电。 |
| 实际工作区 | `/home/cat/ESO-onboard`。先加载 `/opt/ros/humble/setup.bash`，再加载项目自身 `install/setup.bash`，启动 `ros2 launch eso_bringup onboard.launch.py`。板上将 px4_msgs 和四个 ESO 包同工作区编译。进程 maps 确认加载本工作区 px4_msgs 动态库。Release，BUILD_TESTING=OFF。 |
| 启动参数 | 进程指向 `install/eso_bringup/share/eso_bringup/config/onboard_default.yaml`，与板上源码配置一致。启动文件默认 mode=0、enable_control_output=false、allow_placeholder_in_sitl=false。**本次无法读回在线参数或状态，不能据此确认当前业务输出。** |
| 域和网络 | 实际进程 ROS_DOMAIN_ID=0，ROS_LOCALHOST_ONLY=0，与飞控最后存档域 0 相符。仓库 `eso-pregme.service` 中的域 73、ubuntu 用户和旧路径不适用于板上现用服务。检查时仅 lo 有 IPv4，eth0、wlan0、usb0 均未连接。 |
| ROS 发现 | 域 0 默认模式和本机回环探针都未发现 /pregme_control。默认模式延长至 13 秒，仍看不到 /eso/pregme/status 发布者，无业务状态样本。两个独立临时 rclpy 进程可互相发现。原进程仍持有当前接口未分配的旧 IPv4 地址套接字。网络启动后变化是待证假设，未定位根因。不能将本次结果记成八路实测 0/8。 |
| Agent | 板端未找到 MicroXRCEAgent 命令、常见安装目录中的程序、进程或服务。电脑 WSL 有 /usr/local/bin/MicroXRCEAgent 和 v2.4.3 源码，此次未运行。电脑端的安装不会自动为板端提供服务。 |
| 板端数据口 | 仅发现调试控制台，无 /dev/ttyS*、ttyUSB*、ttyACM*。当前设备树检查到的 10 个 serial 节点均 disabled。/boot/firmware/ubuntuEnv.txt 当前 overlays 仅有显示相关项。cat 不在 dialout 组。仅能说明系统未看到可用飞控串口，物理接线未确认。 |
| 飞控 | Windows 本次只发现 COM9 和蓝牙串口，COM5 只有历史记录，WSL 也未见 ttyACM/ttyUSB。**本次未联机读取飞控。** 下列飞控结论均以 12 月 16 日记录为准，重新接入后先复核。 |

## 2　版本判断与程序审查

- `E:\subjects\ESO-onboard`、WSL `~/ESO-onboard`（codex/onboard，9ca81f9）、板端 `~/ESO-onboard` 的四包源码和 config 共 42 个文件，路径与内容汇总 SHA-256 一致。README 同源于研发提交 `a74384fab908635cebf168765cf49620a139f316`。未发现拷贝漏文件。板上安装的 launch、YAML 与对应源码一致。没有重新编译 ARM 二进制或验证所有运行分支。
- 板上 `src/px4_msgs` 的真实标签是 **v1.16.2**，提交 `392e831c1f659429ca83902e66820d7094591410`，与 WSL `~/px4_ros2_ws/src/px4_msgs` 一致。板端源码及安装后的 227 份 msg/srv 均与此旧工作区一致。它匹配旧项目，与刷入飞控的 C1 固件不匹配。
- 旧代码启动时会创建 /fmu/in/vehicle_command、offboard_control_mode、vehicle_thrust_setpoint、vehicle_torque_setpoint 发布端，允许对 mode 和 enable_control_output 做运行期更新。创建发布端不等于已经发出控制消息。**不要把旧程序默认输出关闭当作 C1 编译期只读保护。** 新 C1 仅允许模式 0，禁用控制输出，不接受 SITL 占位或仿真时钟。旧版状态超时使用 200 ms，C1 对原生模式的 VehicleStatus 单独放宽到 750 ms，适应稳定时约 2 Hz 更新。
- 八路接口文件中四份原始内容有变化。位置消息升版本，飞控状态和分配器消息有实际字段差异，推力文件是注释变化。不能靠改两个话题名字完成迁移。下表话题均省略 `/fmu/out/` 前缀，频率是固件上限，未测量硬件实发速率。

| 板上旧版 | C1 目标 | 上限 Hz | 注意事项 |
|---|---|---:|---|
| vehicle_local_position | vehicle_local_position_v1 | 50 | MESSAGE_VERSION 0 → 1 |
| vehicle_attitude | 同名 | 50 | 定义相同 |
| vehicle_angular_velocity | 同名 | 100 | 定义相同 |
| vehicle_status_v1 | vehicle_status_v4 | 5 | nav_state_display、accepts_offboard_setpoints 等字段改变 |
| control_allocator_status | 同名 | 50 | 新增 motor_stop_mask、actuator_group_preflight_check_active |
| vehicle_local_position_setpoint | 同名 | 50 | 参考值可能因工况出现 NaN |
| vehicle_thrust_setpoint | 同名 | 100 | 字段一致，注释不同 |
| vehicle_torque_setpoint | 同名 | 100 | 定义相同 |

## 3　可复用软件与历史证据

以下 `~` 在本节均指 WSL Ubuntu 的 `/home/ubuntu`。项目根为 `~/ESO-simple-quadcopter`。

1. 当前研发分支 `codex/m9-c1-a-dds`，HEAD 仍为 a74384f，**v1.18 工作含未提交改动和未跟踪文件**。不要重置、清理或直接从 HEAD 导出。工具 `tools/export_onboard.py` 读取 Git 提交，直接导出旧 HEAD 会遗漏 C1。
2. 已验证可用于准备板端源码的目录为 `~/px4-hil-artifacts/m9-c1-a-20261213/export-check/clean`。本次按导出规则复核其 src 和 config 共 43 个文件，应用预期的三处 CMake 导出变换后与研发工作区一致。只取源码和配置；不要复制这个临时导出的 build、install、log 或照搬服务模板。相对旧版有 8 处新增或变化，见证据 repro.txt。
3. 目标消息使用 `~/px4-hil-artifacts/m9-c1-a-20261213/candidate/px4_msgs-935addf-src.tar.gz`，SHA-256 `2feba0551b276451c270cbbf2ba52d78f5b4adbd807d4b97662f8fdf1cf5203d`。归档内路径为 src/px4_msgs，260 个 msg 与 1 个 srv 已逐个核对。WSL 参考工作区 `~/px4_ros2_ws_v118`。板端需原生编译。目标八路组合哈希 `20c534fff30fa68c09aa5c70aa6d48144dc041cdbaa4403028de3cd911099fa8`，旧版为 `c24eb99a6bfcb0cf7319222482092c33a0e862fd1764bd0fd49142fc1c18dba0`。
4. 飞控最后确认使用 CUAV FMU v6X 板号 7001，PX4 Release 1.18.0，源码 `935addf1d6bec6e955b155494a52e7eb4b750eb3` 加 CUAV HIL 和 C1 DDS 补丁。编译时间 Dec 16 2026 20:18:52，固件 SHA-256 `a76d93f06bc57a3b648df7aa7301a794bc2c9eec1f694ad163e9eaa823c108a4`，刷写 CRC `0xAFD16A59`。新旧固件版本号和 Git 哈希相同，应核对编译时间。Client 2.4.0 已编入，Flash 余 11,232 B。
5. 最后快照 `~/px4-hil-artifacts/m9-c1-dds-regression-20261216-2028/after/all-1830.json`。SYS_HITL=1、SYS_AUTOSTART=1001、UXRCE_DDS_CFG=0，客户端关闭；UXRCE_DDS_DOM_ID=0、SER_TEL2_BAUD=921600、MAV_1_CONFIG=0。板级 TELEM2 对应飞控侧 /dev/ttyS4，勿将其当作鲁班猫端口。参数元数据 TELEM2 对应 102，需重启，仅供规划，未设置。
6. 12 月 16 日完成新旧各一次原生 jMAVSim HIL。升级后 Hold 100.54 秒，平均升高 3.003 m，水平/高度 RMS 2.82/0.523 cm，无失效保护，已自动上锁。当时未开启 DDS 或接入 ESO。历史报告 `C:\Users\LENOVO\Downloads\CUAV-V6X-DDS-HIL-regression-20261216.html`。本次复核模拟器及启动脚本哈希，重跑主机 CDR→ROS 2 解码 8/8、168 个标量全部一致。这不能代替真机通信。

## 4　下一步实验顺序

1. **先做板端软件隔离验证，可以不接飞控。** 在取得变更授权后留存旧服务文件、校验值和旧工程；另建独立 v1.18 目录，原生编译匹配的 px4_msgs 和 C1 四包。使用干净的 shell，避免叠加 v1.16。核查构建输出 `PX4 v1.18 C1 read-only: ON`、安装清单 `px4_inputs.sha256`、实际加载库及 `px4_v118_readonly.yaml`。不要把旧服务与新节点同时放在同一 ROS 域。
2. **先解决节点可见性。** 保留串口控制台。核对网络是否在启动后改变、Fast DDS 绑定、域、RMW 和启动顺序。授权后在稳定网络条件下启动隔离的 C1 节点，用独立终端验证仅一个 /pregme_control，能读取 mode=0、enable_control_output=false、use_sim_time=false，持续看到 /eso/pregme/status，且没有 ESO 的 /fmu/in 控制发布端。未接飞控时输入无效符合预期。验证后再考虑切换自启动和重启复测。
3. **准备独立数据通道。** 电脑 USB ↔ 飞控承载 jMAVSim，电脑 COM9 ↔ 鲁班猫仅调试，飞控 TELEM2 ↔ 鲁班猫独立 UART 或插在鲁班猫上的另一只兼容 USB 串口适配器承载 XRCE。实际选口前确认线序、电平、设备名、访问权限和端口独占。板端核实并部署匹配的 Micro XRCE-DDS Agent 2.x，可优先评估 2.4.3。当前没有证据表明这条链已接通。
4. **再接入飞控，先做上锁状态的八路只读检查。** 重新核实飞控身份、动力隔离、HIL、参数快照和串口占用。若采用 TELEM2，在单独授权后才启用 Client。只在目标工作区运行 `tools/check_px4_dds_inputs.py --seconds 10 --warmup 3 --json report.json`，该探针在研发仓库，精简导出不含它。记录八路名称、类型、QoS、频率、最大间隔、时间戳与 ESO 回显、状态健康、控制发布端和所有来源的指令。区分未发现发布者、无样本、超时和无效数据。地面可能缺少参考或原生控制量，不要通过伪造输入或绕开保护来达标。
5. **需要空中工况时再安排原生 HIL。** 经明确授权、确认真实动力隔离后，由 PX4 原生控制重复 3 米、100 秒，C1 旁路只读，稳态窗口从 Hold 后 10 秒起取 90 秒。保存机载日志、遥测和探针 JSON。八路稳定且无指令只表示只读链路通过。影子模式和主动闭环还需单独进行接口、控制仲裁、标定、故障回退及准入验证。

相关资料：[项目 C1 说明](m9_c1_a.md) · [HIL 准备计划](m9_hil_readiness_plan.md) · [T14 计划](t14_acceptance_plan.md) · [PX4 v1.18 XRCE-DDS 官方指南](https://docs.px4.io/v1.18/en/middleware/uxrce_dds) · [ROS 2 接口版本说明](https://docs.px4.io/v1.18/en/ros2/user_guide)。

本地证据包位于 `C:\Users\LENOVO\Downloads\M9-LubanCat-HIL-20261222.zip`。包含板上检查摘录、ROS 探针结果、接口哈希、主机复核与历史对照。所有原始开发分支改动均保留。
