# M9-C2-B　CUAV V6X 离机桌面真实传感器迁移

**迁移完成，飞控保持上锁，预检未通过，ESO 输入未全部有效。** 现场确认飞控与鲁班猫离机，MAIN、AUX 等执行器接口未连接，动力系统物理断开。仅限静置桌面检查，继续保持隔离。未执行 C2-C、八路正式验收、控制输出或飞行。

2026-12-23 15:42–15:50，使用 Windows 采集时钟（UTC+8）。此次使用现有 PX4 v1.18.0 固件及其 DDS 补丁，版本 935addf1d6bec6e955b155494a52e7eb4b750eb3，编译时间 Dec 16 2026 20:18:52。重启前后设备 GUID 和版本信息相符。未刷机、编译、安装、启动仿真、变更服务或执行传感器校准。

## 1　变更范围与保存证据

根据 [PX4 v1.18 机型表](https://docs.px4.io/v1.18/en/airframes/airframe_reference)、[机型选择说明](https://docs.px4.io/v1.18/en/config/airframe)与本地固件启动脚本，1001 每次启动写入 SYS_HITL=1。4001 是通用 X 四旋翼，本次用作桌面基线，不代表最终装机标定。保持 SYS_AUTOCONFIG=0、SYS_PARAM_VER=1，不触发全量重置。

| 变更来源 | 参数 | C2-A | 重启后 |
|---|---|---:|---:|
| 经确认写入 | SYS_AUTOSTART | 1001 | 4001 |
| 经确认写入 | SYS_HITL | 1 | 0 |
| 机型默认值变化 | CBRK_SUPPLY_CHK | 894281 | 0 |
| 机型默认值变化 | HIL_ACT_FUNC1、2、3、4 | 101、102、103、104 | 全部 0 |

15:45:00 写入两项并保存。重启前复核 [写入前](at-write-before.txt) 和 [保存后](at-write-saved.txt) 的全表，只有两项值变化，无未保存标志。15:45:06 飞控确认一次正常重启请求。COM5 重枚举，飞控运行时间从重启前约 1,130 秒回落到约 8 秒。心跳 base_mode 从 61 变为 29，重启后 HIL 位清零，vehicle_status.hil_state=0。pwm_out_sim 未运行，实际 PWM 驱动已加载，DShot 未运行。所有 MAIN、AUX 功能均未指派，未测量物理引脚波形。

[迁移前快照](fc-before.txt) · [写入记录](migrate.txt) · [重启应答](migrate-link.log) · [端口变化](enumeration.txt) · [重启初期快照](fc-real.txt) · [收尾](closing.txt)

## 2　真实传感器与估计器

飞控原始话题的设备号、总线、选择器与 EKF 状态交叉核对。下表为 [现场读数](sensor-check.txt)，短时快照仅用于验证来源。

| 传感器 | 实际设备 ID | 主选择 |
|---|---|---|
| 加速度计 | 2818066、6946842、3407882 | 2818066 |
| 陀螺仪 | 2818066、6684698、3407882 | 2818066 |
| 气压计 | 7292689、12084257 | 7292689 |
| 磁力计 | 466977 | 466977 |

所列原始实例读数的 error_count 均为 0。两次读取的三组 vehicle_imu、sensor_combined、vehicle_air_data、vehicle_magnetometer、vehicle_attitude 时间戳均推进。三个 EKF2 实例报告 healthy，filter_fault_flags 均为 0。约开机 153 秒与 290 秒的两次快照中，三组 IMU 的加速度计和陀螺仪 data gap 计数各为 1，未见增加，首次事件来源尚未确定。

本地固件 mavlink_receiver.cpp 使用 1310988、197388、6620172 代表 HIL IMU、磁力计及气压计。历史 CAL 槽仍保留这些编号，本次实时读数和主选择均未使用它们。此处不评价噪声、漂移或装机坐标精度。

## 3　TELEM2、鲁班猫及 ESO

- UXRCE_DDS_CFG=102、UXRCE_DDS_DOM_ID=95、UXRCE_DDS_PTCFG=1、SER_TEL2_BAUD=921600、UXRCE_DDS_FLCTRL=0 保持。飞控开机约 8 秒时 XRCE 尚未连接，后续多次检查均为串口已连接并对时收敛。没有重启 Agent 或鲁班猫，重连准确时刻未测定。
- [板端前](board-before.txt) 和 [板端后](board-after.txt) 显示同一 MicroXRCEAgent 2.4.3 进程独占 ttyS0。eso-onboard.service 仍 enabled、active、NRestarts=0，实际节点及库来自 v118 工作区。旧版未见启动。ROS_DOMAIN_ID=95、ROS_LOCALHOST_ONLY=1，Fast DDS。
- [重连后参数读回](ros-reconnected.json) 只有一个 ESO 节点，mode=0，enable_control_output、allow_placeholder_in_sitl 和 use_sim_time 均为 false。读回窗口内 201 条状态均为请求和实际模式 0、输出关闭。
- [约 4 秒的只读核验](ros-confirm.json) 收到 821 条 sensor_combined、8 条飞控状态、200 条姿态、400 条角速度、200 条本地位置、200 条分配器及 200 条 ESO 状态，所查各流时间戳均严格递增。13 次图查询未见 /fmu/in/ 发布者。短时检查无法排除查询间隙的事件。
- 按 ESO 回显时间戳精确查询窗口内的来源，分配器和角速度各匹配 200/200，位置及姿态各 199/200。各 1 条未匹配记录原因不确定，不据此计算丢包率。未保存逐帧 DDS 录包，结果是在线汇总。

## 4　未通过项及边界

**保持飞控上锁，动力与执行器断开。** 收尾为 Disarmed、prearmed=false、ready_to_arm=false、pre_flight_checks_pass=false，未进入 failsafe。飞控报告 safety_off=true。CBRK_IO_SAFETY=22027、CBRK_USB_CHK=197848、CBRK_FLIGHTTERM=121212 仍为固件原有旁路值，涉及 IO 安全、USB 检查及特定飞行终止功能，详见 [PX4 v1.18 参数说明](https://docs.px4.io/v1.18/en/advanced_config/parameter_reference#CBRK_IO_SAFETY)。本轮未更改这些值。桌面数据不构成通电执行器、解锁或飞行许可。

- 本地水平位置和水平速度无效，高度和垂向速度有效。GPS_1_CONFIG=0、GPS_2_CONFIG=0，未选择 GPS，未核验 GNSS 或 RTK。原有 SYS_HAS_GPS=1 保留。
- health_report 的 arming_check_error_flags=17956864，对应本地定位、系统和全局定位分类。警告位 128 对应遥控。系统分类未细分根因，不能把全部异常归于 GPS。health_error_flags=0 不能替代飞行预检。
- 两次重启后 ESO 检查窗口均见 input_valid=false、validity_flags=206、fault_flags=34。故障位 2 对应本地位置，位 32 对应分配器。200 条匹配的分配器回报均为力矩未达成、推力达成，停止及故障电机掩码为 0。199 条匹配的位置均为水平位置和水平速度无效。未导出 ESO 内部接收年龄，未排除并发超时。未屏蔽故障或改变时限。

## 5　参数备份与离线核验

[全量参数](all-1830.json) 由两次独立读取获得。1,086 项在用，744 项按名补读，两次 1,830 项原始字节一致。[在用参数文件](CUAV-V6X-C2-B-real-sensors.params) 已逐项按类型回读，设备与本地 CRC32 均为 0x03DFB1ED。CRC 按固件规则排除 69 项易变参数，双读比较仍覆盖它们。未做回写测试。

与 [C2-A 全量快照](c2a-baseline.json) 对照，1,823 项值未变，149 项 CAL 参数全部一致。在用标志新增 256 项、减少 17 项。这些是运行模块差异，不计作写入次数。[差异清单](changes.json) · [参数复核](validation.json) · [文件校验](SHA256SUMS.txt)

仅需在解压副本内运行 python -B audit.py 即可离线复核。其余现场程序仅作记录，请勿重放。COM5、COM9 本次会话已关闭，Windows USB 归属未变，机载日志未开启。含设备标识，请在本地保存。下一阶段为另行确认的 C2-C 静态基线采集。
