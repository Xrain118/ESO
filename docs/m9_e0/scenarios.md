# M9-E0 主机合成场景与复验

仅用于 Linux 研发主机。所有运动、故障、操纵量、电池值、合成参数和电机指令均为测试信号。无飞控、无真实串口、无真实 Agent、无板端部署。测试命令不会启动实际的 systemd 单元。通过这些检查不能判定鲁班猫性能、无桨验收或实飞资格。

## 环境与命令

从研发仓库根目录执行。Ubuntu 22.04、ROS 2 Humble、Fast DDS、rclpy、rosbag2_py 与 SQLite3 插件、PyYAML。合成与分析还需 NumPy、pyulog。此机使用 NumPy 2.2.6 和 pyulog 1.2.4。默认引用 `~/px4_ros2_ws_v118/install` 中的 px4_msgs 和本工程 `install/eso_interfaces`，可用 `PX4_INSTALL` 与 `ESO_INSTALL` 指定各自的 install 根目录。消息定义摘要由记录器实际核验。

```bash
run=$(mktemp -d -p output/m9-e0 repeat.XXXXXX)
bash test/m9_e0/run.sh sample "$run/sample"
bash test/m9_e0/run.sh stress "$run/stress" 90 2
```

每条命令的目标目录须为新路径。已有目录会被拒绝。若从干净工作树开始，请先 `mkdir -p output/m9-e0`。将 `sample` 替换成 `bag` 可省略报告生成。两条路径都先生成、序列化真实消息类，以固定节拍直接投递给生产记录器，不初始化 DDS。试验目录内 `session.txt` 指向录包目录，合成 ULog、QGC 文本参数、人工记录和分析结果分开放置。

第三条命令采用真实本机 SSH 协议，需 util-linux 的 unshare、iproute2、允许非特权用户命名空间的内核、`/usr/bin/python3` 可用的 Paramiko 3.x。已安装系统包时直接运行最后一行。仅装在用户 site 的包在隔离环境中不可见。以下为本机使用的独立依赖装法，依赖系统 python3-cryptography 与 python3-cffi-backend。可预先缓存 wheel 后加 `--no-index --find-links 目录` 离线安装。

```bash
export E0_SSH_LIB=$(mktemp -d)
python3 -m pip install --target "$E0_SSH_LIB" --only-binary=:all: --no-deps \
  paramiko==3.5.1 pynacl==1.6.2 bcrypt==5.1.0
bash test/m9_e0/run.sh dds "$run/dds"
```

命名空间或隔离断言失败即中止。不要改用主机网络、实机域或手工绕过检测。测试的 SSH 服务仅在私有回环临时端口使用内存临时密钥，不提供命令行或转发，不登录任何外部主机。

## 端到端与压力结果

`synthetic.py` 构造 21 路 v1.18/ESO 测试消息。前 4 秒含一次仅解锁未离地，随后两段各 14 秒，包含地面、解锁、上升、悬停、水平运动、下降与上锁。初始位置无效且力矩未达成，先恢复力矩再恢复位置，故障按 34、2、0 变化。测试包含原始 NaN。ULog 采用最小二进制格式，含 timesync_status、vehicle_local_position、actuator_motors，生成 15 ppm 的合成时钟偏差。

- `output/m9-e0/example` 的 32 秒合成试验共 29,280 条，完整读回 2 卷，队列峰值 57。按话题对投递及落盘的完整 CDR 顺序计算 SHA-256 并逐路相等。逐条反序列化，核对上锁状态的七次取值段及零控制输出。原生 SequentialReader 在独立临时副本再次遍历全部分卷，避免 SQLite 即使以 READ_ONLY 打开也可能产生 WAL 或 SHM 辅助文件。
- 一键报告解析 32 个同源对时交换，PX4 启动时钟映射到 Agent 时钟的拟合漂移约 −15 ppm。两段悬停候选，故障 34 共 63 帧。自动检查报告中的阶段、指标、事件、附件、图数和各项校验值。样例生成时输出 48 幅 SVG。
- `output/m9-e0/stress-2x` 启用与关闭录包各运行 90 秒，生成器均为每秒 1,830 条。关闭时单核 CPU 10.00%，峰值 RSS 61,636 KiB，开启时分别为 28.89% 和 73,532 KiB。写入和读回 164,700 条，队列峰值 42，写入调用最大 8.48 ms，排队最大 10.86 ms，溢出 0。会话共 39,476,857 B，平均 438,643 B/s。CPU 包含消息生成、CDR 编码和摘要，两次为独立进程运行。该对照未计入线上 DDS 接收成本，不能用来推断鲁班猫或实际 ESO 节点的负载增量。

## SSH、网络与仿真串口

`dds.py` 在域 93、仅回环、私有网络和私有共享内存中运行。测试管理器使用独立进程会话、空标准输入和文件日志启动生产记录器，接收 READY 通知。关闭 SSH 连接和 PTY 终端，再次登录查看状态，另一次登录发起 SIGTERM。合成桥采用 Best Effort、Transient Local，合成 ESO 使用 Reliable、Volatile。先等待无写端，稍后启动发布节点，再接通由 PTY 节拍触发的模拟 PX4 数据源。只向固定的输出与诊断话题发送合成消息。

`output/m9-e0/isolated/dds.json` 中共发出并逐话题读回 7,524 条，59 次图抽查，确认 ESO 节点计数 1，队列峰值 21，溢出及 RMW 报失均为 0。每个统计窗口两端各舍去 100 ms，按接收墙钟核对。全程均保留原始数据。

| 场景 | 统计秒数 | ESO 状态 | PX4 姿态 |
|---|---:|---:|---:|
| SSH 退出和终端关闭后 | 1.8 | 90 | 90 |
| 关闭私有 lo 期间 | 1.8 | 90 | 90 |
| 断开模拟串口 | 2.8 | 140 | 0 |
| 重建模拟串口 | 1.8 | 90 | 90 |
| 销毁并重建模拟桥与 ESO 节点后 | 1.8 | 90 | 90 |

断流和恢复事件均由记录器识别，最终正常封存。这里验证了 SSH 会话关闭后独立进程的持续性、私有网络断链时的本机传输和模拟数据源恢复。实际 systemd 权限与关机次序、Wi-Fi 断联、UART0 DMA、真实 XRCE 重连、介质掉电和重启后的可恢复边界仍需另行无桨验证。
