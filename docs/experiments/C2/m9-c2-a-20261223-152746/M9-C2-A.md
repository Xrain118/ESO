# M9-C2-A　离机桌面只读检查与迁移前参数备份

2026-12-23 15:28–15:33（UTC+8，以 Windows 采集时钟为准）。**只读检查及参数备份完成，真实传感器迁移未执行。** 用户现场确认飞控和鲁班猫均离机、动力物理断开、TELEM2 接线未变。未执行安装、编译、刷写、参数写入、校准、设备重启、服务切换、控制指令或仿真。未打开鲁班猫数据串口做测试。COM5 和 COM9 会话均已关闭，USB 归属与检查前一致。

## 1　现场状态

| 检查项 | 本轮观测 |
|---|---|
| CUAV FMU V6X | COM5，3163:004c。PX4 Release 1.18.0，源码 935addf1d6bec6e955b155494a52e7eb4b750eb3，编译时间 Dec 16 2026 20:18:52。设备 GUID 与 B5-I 收尾一致。未回读固件镜像 |
| 飞控安全状态 | 前后均为 Disarmed、armed=false、prearmed=false、ready_to_arm=false，未进入 failsafe，日志未记录。Commander 报告 Hold、prearm safety 为 Off。心跳 HIL 位为 1 |
| 传感器环境 | SYS_HITL=1，SYS_AUTOSTART=1001，SYS_AUTOCONFIG=0。两次 sensor_combined 查询只有话题标题，没有样本。未验证真实传感器或校准有效性 |
| 飞控 XRCE | 两次均为串口已连接、时间同步收敛。UXRCE_DDS_CFG=102、DOM_ID=95、PTCFG=1、FLCTRL=0，SER_TEL2_BAUD=921600 |
| 鲁班猫 | 调试口 COM9，CH340。MicroXRCEAgent 2.4.3 进程 1857 独占 /dev/ttyS0，921600。未变更手动启动方式 |
| ESO | eso-onboard.service 为 enabled、active/running，NRestarts=0。主进程 2013，节点进程 2028，实际工作区 ESO-onboard-v118，动态库来自 px4_ros2_ws_v118。v118.conf 摘要与 B5-G 相同，未见旧版节点。未用重启测试自启 |
| ROS | ROS_DOMAIN_ID=95，ROS_LOCALHOST_ONLY=1，rmw_fastrtps_cpp。mode=0，enable_control_output=false，allow_placeholder_in_sitl=false，use_sim_time=false |

[物理条件与心跳](precheck.json) · [飞控检查前](fc-before.txt) · [飞控检查后](fc-after.txt) · [板端检查前](board-state.txt) · [板端检查后](board-end.txt)

## 2　ESO 只读状态

备份前后各用临时只读节点观测约 4 秒。两个窗口分别收到 201、201 条状态，最大接收间隔分别为 20.122、20.414 ms。仅发现一个 pregme_control 节点和一个状态发布者。两个窗口各查 ROS 图 13 次，域内未见 /fmu/in/ 发布者。观测有时间边界，未做持续控制指令抓包。

402 条状态的 requested_mode 和 active_mode 均为 0，output_enabled=false。input_valid=false，validity_flags=223，fault_flags=14（2、4、8，分别对应本地位置、姿态、角速度）。有效位反映内容，安全门还检查接收新鲜度。当前处于 HIL 且无仿真输入，未从这两个窗口判定硬件故障，也未判定真实输入健康。未屏蔽任何故障。

[前窗](ros-start.json) · [后窗](ros-end.json) 中 states 字段依次为请求模式、实际模式、输出许可、输入有效、有效位、故障位。

## 3　备份及完整性

读取自 COM5，MAVLink 目标 1/1。使用 12 月 16 日 DDS 发布固件的元数据核对参数名、类型和 volatile 标志。参数值全部来自本次飞控。

| 文件 | 内容 |
|---|---|
| [CUAV-V6X-C2-A-before-migration.params](CUAV-V6X-C2-A-before-migration.params) | QGC 文本格式，847 项在用参数。已逐项按类型还原 4 字节核验，未做设备回写测试 |
| [all-1830.json](all-1830.json) | 847 项在用和 983 项非在用，包含类型、数值、原始小端字节、在用标记及索引。供离线对比，不直接导入 |
| [pass1.json](pass1.json) · [pass2.json](pass2.json) | 两次列表请求及按名补读，15:31:47.867 至 15:31:55.133，1830 项均逐字节一致 |
| [validation.json](validation.json) | 索引、类型、回读、CRC32 和文件 SHA-256。飞控与本地均为 0x82631615，CRC 仅覆盖在用非易变项，66 项易变参数仍参与双读比较 |
| [capture-link.log](capture-link.log) | 参数请求与心跳记录 |
| [SHA256SUMS.txt](SHA256SUMS.txt) | 本目录普通文件摘要，清单自身除外 |

飞控前后 param show -a 的全部 1830 条记录、在用索引及标记一致，未见未保存项。参数 set 计数均为 76，export 均为 0。以上是运行时参数快照，未制作存储器镜像。

## 4　历史对照与迁移边界

- [ULog 对照](ulog-match.json) 显示 B5-F、G、H、I 各自的 847 项初始参数与本次在用集合完全一致，原始 4 字节无差异。另 983 项不在 B5-I 的初始参数表内。
- [历史差异](history-diff.json) 显示 B5-B 收尾的 989 项在用参数中有 142 项本次未标为在用，仍全部收录。与 B5-B 收尾参数表按文本显示比较，数值差异只有 CAL_GYRO3_XOFF、YOFF、ZOFF。B5-F 起已是本次值，原因未定。与 12 月 16 日 DDS 回归的全量字节快照比较，另有 3 项 XRCE 配置和 2 项飞行计数或累计时间差异。
- 当前 HIL_ACT_FUNC1–4 为 101–104，PWM_MAIN_FUNC1–4 均为 0。CBRK_FLIGHTTERM=121212、CBRK_IO_SAFETY=22027、CBRK_SUPPLY_CHK=894281、CBRK_USB_CHK=197848。以上仅记录现状，后续迁移需单独核对机型、输出映射、安全配置和传感器校准。**本备份属于 HIL 环境，不能作为实机飞行配置使用。**
- 本轮到 C2-A 为止。未开展 C2-B、B5-J 或 900 秒 HIL，未改变飞控或板端运行配置。

## 5　复核与采集异常

首次 ROS 查询使用了当前 Humble 顶层 init 不支持的参数，在创建节点前退出。核对本机接口后改用 Context.init，关闭探针日志初始化，前后两窗均成功。首次飞控串口查询收到回复，但末尾提示符包含终端控制字符，第一次解析及重试均超时。修正本机提示符识别后完整读取。保留 ros-before.txt、ros-compat.txt、flight-start-link.log 和空的 flight-start.txt，均不参与正式判定。

只需在解压副本内用 Python 运行 verify.py 即可离线核对两次读取、文本导出和 CRC。historical.py 与 ulog_match.py 另依赖同级历史资料。其余现场脚本仅用于保留采集方法，请勿直接重放。本地记录含设备标识，按私有实验数据保存。
