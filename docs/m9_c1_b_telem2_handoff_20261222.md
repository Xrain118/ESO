# M9-C1-B 交接｜鲁班猫与 CUAV V6X 的 TELEM2 实机联调

2026-12-22，Asia/Shanghai。**从上锁状态的真实串口通信检查开始。** 用户最后报告飞控已上电，通信线已接好。尚未在接线后读取两端状态，也没有真实 XRCE 会话、八路飞控样本或 ESO 实机闭环的通过记录。

本页更新了[早期鲁班猫交接](m9_lubancat_handoff_20261222.md)中的安装、串口和发现状态。[C1-A 接口说明](m9_c1_a.md)仍适用于消息契约与检测方法。无需重复刷机、安装 Agent、编译工作区或短接回环。

## 新对话先做什么

1. **先核实现场。** 确认飞控上锁、真实动力隔离、鲁班猫 8 和 10 脚间的临时短接线已拆除。照片不能可靠辨认线色，尤其有两根黑线。若针位、电平或供电有疑问，先断电再核查，勿带电换线。连着飞控时严禁再运行 `loop.py`、`loop2.py`、合成注入脚本或向串口发送任意测试字节。
2. **只读检查两端。** Windows 先枚举串口，核对设备身份和占用。COM9 是 CH340 调试口，MobaXterm 需释放它，不能同时打开。先读提示符，若需登录由用户本地输入密码。COM5 曾出现，需重新识别飞控 USB，检查 QGC、jMAVSim 或其他程序是否占用，勿强制抢占。板上核实旧服务、Agent、ROS 域、网络、串口权限和占用。读取飞控身份、上锁状态、HIL 与参数，保存新快照，和下表对照。
3. **先报告差异和实施方案。** 本次交接只记录进展。启用 Client、重启飞控、停旧服务、切换自启动或开始 HIL 应按用户后续明确授权执行。当前目标始终是 PX4 原生控制、ESO 模式 0 只读。不要解锁、切 Offboard 或启用控制输出。
4. **解决域冲突后才接通 Agent。** 若仍沿用飞控域 0，建议在获准后临时停止旧服务，保留原服务文件与开机设置。确认旧节点和其他控制发布端已退出，再让新版 ESO、探针与飞控 Client 在同一域通信。不要让旧版接入真实 DDS 数据。留意鲁班猫重启会使旧服务再次启动。
5. **按顺序验证。** 先用干净的 v1.18 环境验证唯一的只读节点及参数，再确认串口独占，启动板端 Agent。若 Client 仍关闭，单独确认后再按实际参数元数据配置并复核重启结果。分别记录 Agent 串口打开、Client 建立会话、DDS 实体创建、真实话题发布和 ESO 收到样本，不能互相替代。
6. **留存证据并退出。** 保存联调前后参数、Agent 日志、ROS 图、探针 JSON、异常和是否有控制指令。先断开真实 XRCE 数据链、退出手动 C1，再按原状态恢复获准临时停止的旧服务。恢复旧版前确认不会与真实飞控同域通信。

## 三条线路

| 用途 | 两端及设置 |
|---|---|
| 调试 | 电脑 COM9 ↔ 鲁班猫 `/dev/ttyFIQ0`，1500000、8N1、无流控。保留给终端 |
| HIL / 遥测 | 电脑 USB ↔ CUAV V6X。曾见 COM5，接线后未重认 |
| 真实 XRCE-DDS | 飞控 TELEM2（UART5，飞控侧 `/dev/ttyS4`）↔ 鲁班猫 UART0_M2（板侧 `/dev/ttyS0`），目标 921600、8N1、无流控。飞控外壳另标的 UART4 是不同接口 |

计划针位按编号核实，不能由照片颜色推断。TELEM2 的 2 TX → 鲁班猫 40Pin 物理 10 RX，3 RX ← 8 TX，6 GND ↔ 6 GND。1（5 V）、4（CTS）、5（RTS）分别绝缘悬空。两端独立供电，确认 3.3 V 逻辑兼容。[CUAV 接口图](https://manual.cuav.net/controller/Pixhawkv6x_manual_en.pdf#page=6) · [Pixhawk 接口标准](https://raw.githubusercontent.com/pixhawk/Pixhawk-Standards/master/DS-009%20Pixhawk%20Connector%20Standard.pdf#page=6) · [鲁班猫 4 V1 引脚图](https://doc.embedfire.com/linux/rk3588/quick_start/zh/latest/quick_start/40pin/40pin.html)

## 飞控基线和板端实测

- CUAV FMU v6X，板号 7001，PX4 Release 1.18.0，源码 `935addf1d6bec6e955b155494a52e7eb4b750eb3` 加 CUAV HIL 与 C1 DDS 补丁，含 Client 2.4.0。新旧固件版本和源码哈希相同，复核编译时间 `Dec 16 2026 20:18:52`。12 月 16 日原生 jMAVSim HIL 完成约 3 m、100 s 回归，当时未开启 DDS。
- **飞控历史值**来自 WSL `~/px4-hil-artifacts/m9-c1-dds-regression-20261216-2028/after/all-1830.json`。本轮板端操作未写飞控参数，当前上电后的值未知。

| 参数 | 12 月 16 日快照 | 后续复核 |
|---|---|---|
| `SYS_HITL`、`SYS_AUTOSTART` | 1、1001 | 核对仿真配置与动力隔离 |
| `UXRCE_DDS_CFG` | 0，关闭 | 若仍为 0，接线后不会自动建立会话。该固件元数据中 TELEM2 为 102，变更需重启，尚未执行 |
| `UXRCE_DDS_DOM_ID` | 0 | 确认真实域。仅改板端环境变量不能替代 Client 域配置 |
| `SER_TEL2_BAUD`、`UXRCE_DDS_FLCTRL` | 921600、0 | 核对速率与无硬件流控 |
| `MAV_0_CONFIG`、`MAV_1_CONFIG`、`MAV_2_CONFIG` | 101、0、1000 | 查实际运行实例和其他串口用户是否占用 TELEM2 |

- 鲁班猫 4 V1，aarch64，Ubuntu 22.04.5、Linux 6.1.84、ROS 2 Humble、Fast DDS，用户 `cat`。下文板端 `~` 指 `/home/cat`。
- 旧版 `~/ESO-onboard` 用 px4_msgs v1.16.2，`eso-onboard.service` 保持 enabled，最近一次重启后 active。域 0、`ROS_LOCALHOST_ONLY=0`。虽读到 mode=0、输出关闭，仍创建四个飞控控制发布端。上次未切换自启动。
- 新版 `~/px4_ros2_ws_v118` 与 `~/ESO-onboard-v118` 已独立原生编译。260 msg + 1 srv、43 个源码和配置文件校验通过。编译日志为 `PX4 v1.18 C1 read-only: ON`，启动选择 `px4_v118_readonly.yaml`。应读回 `mode=0`、`enable_control_output=false`、`allow_placeholder_in_sitl=false`、`use_sim_time=false`，无 ESO 的 `/fmu/in/*` 发布端。验证结束已退出。
- 本机域 94、`ROS_LOCALHOST_ONLY=1` 验证 300 秒收 14,999 条状态，最大间隔 21.8 ms。合成输入 8/8，拒绝 8 个错误启动和 4 次热更。无飞控输入时探针 FAIL 是预期阴性对照。**两者均不能当成实机通信结果。**
- 发现问题复测时，两个域中回环设置相同的探针 13 秒各收到 650、651 条状态，不匹配的均为 0。早期旧进程持有失效 IP 的问题曾在重启后消失，根因未完全确定。若复现先查进程环境、网卡地址、套接字、RMW 和启动顺序，优先用独立 rclpy 或无 daemon 探针。
- Micro XRCE-DDS Agent 2.4.3 已隔离安装，绝对路径 `~/opt/micro-xrce-dds-agent-2.4.3/bin/MicroXRCEAgent`。三轮板内虚拟串口测试共 15/15 应答，最后检查未运行。真实会话未验证。
- `/boot/firmware/ubuntuEnv.txt` 保留 DP/HDMI 插件，追加 `rk3588-lubancat-uart0-m2-overlay`，备份为 `/boot/firmware/ubuntuEnv.txt.pre-uart0-20261222-165926.bak`。`cat` 已加入 dialout。重启确认 `/dev/ttyS0` 映射到 `fd890000.serial`。短接 8、10 脚时两轮收发共 865,696 字节，零错误。内核曾提示 `dma-names` 缺失，实机负载仍需观察。测试后已释放串口。

## 只读诊断入口

板端可先运行以下只读命令，不打开数据串口。

```bash
id
ls -l /dev/ttyS0
readlink -f /sys/class/tty/ttyS0/device
systemctl --no-pager show eso-onboard.service -p ActiveState -p MainPID -p NRestarts
systemctl is-active serial-getty@ttyS0.service
pgrep -af 'pregme_control_node|MicroXRCEAgent|ModemManager'
fuser -v /dev/ttyS0
ip -br addr
```

**真实链路不要直接用** `~/m9-c1-b-evidence/local`，它固定域 94 和回环 1。板端 Agent 使用原生 Fast DDS，不能假定它会跟随 ROS 专用环境变量。若采用历史域 0，先排除旧服务和其他命令源，再在每个干净终端依次加载 `/opt/ros/humble/setup.bash`、`~/px4_ros2_ws_v118/install/local_setup.bash`、`~/ESO-onboard-v118/install/local_setup.bash`，显式设置匹配的域、RMW 和回环策略。确认 `ros2 pkg prefix px4_msgs` 指向 v1.18。板端 Agent 应独立进程运行，不混入旧 ROS 库。

授权并核实上述条件后，分别使用以下入口。探针在板端研发副本中，精简部署分支不含探针。

| 用途 | 命令 |
|---|---|
| C1 手动启动 | `ros2 launch eso_bringup onboard.launch.py` |
| 节点、参数、发布端和状态 | `python3 ~/m9-c1-b-evidence/probe.py 12` |
| Agent 串口模式 | `~/opt/micro-xrce-dds-agent-2.4.3/bin/MicroXRCEAgent serial --dev /dev/ttyS0 -b 921600 -v 4` |
| 真实八路只读探针 | `python3 ~/m9-c1-b-evidence/diag/tools/check_px4_dds_inputs.py --seconds 10 --warmup 3 --json ~/m9-c1-b-evidence/telem2-$(date +%Y%m%d-%H%M%S).json` |

八路均以 `/fmu/out/` 开头。检查 `vehicle_local_position_v1`、`vehicle_attitude`、`vehicle_angular_velocity`、`vehicle_status_v4`、`control_allocator_status`、`vehicle_local_position_setpoint`、`vehicle_thrust_setpoint`、`vehicle_torque_setpoint`。记录类型、QoS、频率、最大间隔、时间戳、ESO 回显、健康状态和所有来源指令。状态超时 750 ms，分配器 250 ms，其余 200 ms。区分未发现发布者、无样本、超时、无效值。地面工况可能缺参考或控制量，结合飞控日志解释，禁止用假数据补齐。后续空中工况另行授权，考虑原生 HIL 3 m、100 s，C1 只读旁路。影子、闭环、T14 和 G6 均未通过。

## 本机资料

- WSL 工程 `/home/ubuntu/ESO-simple-quadcopter`，研发分支 `codex/m9-c1-a-dds` 含未提交改动，保留现场。另有本地快照 `codex/m9-c1-b-source`（`43f0e4f`）。GitHub [codex/onboard 已发布提交 f744eb5](https://github.com/Xrain118/ESO/commit/f744eb535e03939c9b10f5535e569be70004ec6f)，旧版 `9ca81f9` 可回溯。
- WSL `~/px4-hil-artifacts/m9-c1-b-20261222/M9-C1-B.md` 和同目录 `records/`。Windows `C:\Users\LENOVO\Downloads\M9-C1-B-LubanCat-20261222-f744eb5.zip`、`C:\Users\LENOVO\Downloads\M9-UART0-20261222\results.txt` 与 `boot.txt`。
- 板端 `~/m9-c1-b-evidence/` 保存检查结果，`~/m9-agent-2.4.3/local/` 保存 Agent 构建与自测记录。不要将本地记录、个人路径和硬件快照上传到公开仓库。
