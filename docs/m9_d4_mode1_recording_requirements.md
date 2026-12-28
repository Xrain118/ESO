# M9-D4 后续 Mode 1 记录需求与 D4.1 接口草案

仅用于未来另行批准的单机只读实验设计。当前标定 INCOMPLETE。本文不提供启用、解锁、部署或飞行步骤。保持 D0 生产代码、消息和门控不变。

## 需要回答的三个问题

1. 记录覆盖了哪个机体、进程及配置。每次记录用独立会话 ID，包含装配版本、桨电池与载荷、飞控身份、固件及参数快照、节点二进制和依赖摘要、消息版本及 .msg 全文、构建开关、P1 原件与规范 SHA-256、水印、实际读取结果、测量原件及精度。
2. 节点当时能看到什么。保存原生源戳和发布戳，桥接方式、对时协议、每次记录与节点接收的本机时间及回调顺序分别保留。ROS 图须记录全部 /fmu/in/*，含短命发布者、所属进程、节点全名、GID、创建/销毁和各类 publish 调用以及发送结果，涵盖进程启动前至退出后。图快照建议 ≥4 Hz，只作旁证。采集器自身需有独立首尾、丢失计数与完整性监视。分开记录无写端、有端未发、无消息和生命周期缺失。
3. 观测器实际用了什么。普通状态约 50 Hz，角速度可达 100 Hz。只录 bag 与 ULog 无法补回中间拍。建议 D4.1 以单独版本的无阻塞诊断记录保留以下内容。

## ROS 2 与 ULog 对应项

ROS 2 业务前缀为 /fmu/out/。后缀版本仅在 ROS 侧使用。保存全速原始消息与 QoS，ULog 另存同名无版本 uORB、实例号、字段类型、丢包事件、日志格式与固件版本。各帧都需 timestamp，有 timestamp_sample 的流保留该字段。下列为容量规划频率，来自封板和 D0 配置，不构成实机验收线。

|ROS 后缀或绝对名|目标 Hz|最低载荷|
|---|---:|---|
|vehicle_local_position_v1|50|x y z vx vy vz，xy/z/v_xy/v_z_valid，xy/z/vxy/vz_reset_counter|
|vehicle_attitude|50|wxyz q、quat_reset_counter|
|vehicle_angular_velocity|100|FRD xyz|
|vehicle_status_v4|2 或状态变化|arming_state、failsafe、nav_state、时间纪元|
|control_allocator_status|50|推力力矩 achieved、两种 unallocated、motor_stop_mask、handled_motor_failure_mask、actuator_group_preflight_check_active、饱和数组|
|vehicle_local_position_setpoint|50|位置、速度、acceleration、yaw、yawspeed，含 NaN 原值|
|vehicle_thrust_setpoint、vehicle_torque_setpoint|各 100|归一化 FRD xyz，原生输入|
|timesync_status|1，保留全部交换|remote_timestamp、两 offset、round_trip_time、source_protocol，记录多实例|
|/eso/pregme/status|50|完整 PregmeStatus，含控制输出与原生输入、所有位、状态周期、计数、水印与两路全部 ESO 字段。无等价 ULog 时不可代填|

辅助 ULog 及已有对应 ROS 记录包括 battery_status 的 voltage_v、current_a、remaining、温度与电池实例（10–20 Hz），actuator_motors、actuator_outputs 的 control、output、noutputs 与通道映射（至少 100 Hz 或原频率），esc_status 的各桨 RPM、电压电流、温度和故障（可用全速），vehicle_land_detected 的 landed、ground_contact（10–20 Hz），估计器健康、滤波、振动、饱和和重置记录。保留量程、无效槽位、标度、控制分配、驱动反解、日志抽取配置及传感器延迟。离地依据不足不认定悬停。

## 同进程逐事件接口 v1 草案

D4 以 CSV 验证结构。未来可用定长二进制加离线转换，保持原始记录和源索引。推荐单生产路径分配递增 seq，回调入口读 steady_us 再读 wall_us，记录实际执行序。多线程时另记排队、开始、结束和共享状态提交序。头部注明会话、平台、浮点宽度、字节序、时钟域及摘要。每个流转、定时检查、模式变化和失败路径也必须记一行。

|字段|语义|
|---|---|
|session、seq、topic、mode、epoch、decision|会话内从 1 连续，epoch 在第二条合格见证时加 1，decision 是接收、隔离或观察判定|
|timestamp、timestamp_sample、wall_us、steady_us、bag_ns|前两者保留原始整数 μs，接收双钟为同进程整数 μs，记录时间独立 ns|
|原始载荷与原始行索引|按 [字段字典](../tools/m9_d4/schemas/dictionary.json)，事件 topic 为原始流、mode 或 status。status 行代表发布定时器，未发布的独立检查可用 tick|
|used_us、held_us|当前位置选 [推力,姿态]，转动选 [力矩]。前次保持按 [测量,推力,姿态] 或 [测量,力矩]。首次保持为空数组|
|budget_us|逐项 min(墙钟剩余,单调剩余)，顺序为当前测量、used_us 对应项、held_us 对应项。建议同时保留两种原始剩余量及对应接收序号|
|known、held_known、h_before、h_after、innovation、disturbance|double 三元组，前拍保持及积分前状态初始化时为空数组。测量与命令仍为原 float32 载荷。NED 速度与加速度、FRD 角速度与角加速度|
|dt_s、integrated、update_count|本拍实际秒数、是否完成积分、更新后双路总计数。首拍 dt=0、不增加计数|
|history_clear、有效及故障掩码、复位原因、reset_count、eso_fault_count|区分估计器变更、失信、保持到期、模式重启和数值失败，注明受影响历史。建议为各清空分配独立序号并保留拒收前高水位、epoch 下界及守护输入|

D0 现有状态能给出最近一次端点，缺回调序、双钟、选择时的历史与保持预算、完整内部 double 状态及每次清空细节。隔离测试记录器不是生产接口。D4.1 建议独立设计和回归，先以非阻塞环形缓冲、低优先级批量落盘做离线容量与延迟验证，记录溢出、截断及序号缺口，不阻塞观测回调，不反馈到估计或控制。

## 时间、阶段与最短窗口

- 同机 Agent 域仅用于已确认桥转换的时间戳。另用可识别的同步锚点、源时钟和两侧记录序号建立分段映射，附残差、漂移、有效区间和最大不确定度，重启或时钟跳变处分段。ULog 启动时钟、ROS bag、节点双钟不得直接拼接。当前解析器只接受同域事件，跨域证据单独复核。
- 全程保留冷启动、建信、丢失与恢复、模式请求与生效、EKF 及 Commander 回退、无效期、饱和、失效后的两个通道初始化及首次积分。实验阶段另记人工起止、载荷方向与有效时段。外扰真值需独立标定仪器、观测点、力臂、参考系和时间同步，不能从 ESO 峰值生成。
- 描述性窗口下限为 2 s 且两路各 100 个不同积分，按约 50 Hz 的较慢通道选取。PSD 至少 64 个连续样本，2 s 的频率分辨率约 0.5 Hz。建议稳态至少 20 s，低频实验至少覆盖多个周期。保留加载前后与完整恢复，即使始终未稳定。实机强制性能窗尚未冻结。

## 存档及容量

建议目录为 机体编号/日期_会话ID/，下分 raw/bag、raw/ulog、diagnostics、publishers、profile、clock、events 和单独 derived。原始文件关闭后生成相对路径、字节数、起止、版本、时钟域、记录器丢帧与 SHA256SUMS.txt。原始包只读，转换表记录完整映射关系。保留失败及未完成材料。

约 553 个输入和状态事件每秒。若平均每事件另加 256 B，每秒约 142 kB，每小时约 510 MB。若 150 个更新各额外占 384 B，每小时再约 207 MB。合计约 0.72 GB/h，未含 bag、ULog、图记录、文件系统及索引。CSV 文本会更大。按两倍以上余量做离线压力验证，实测峰值写入、队列水位、CPU、内存、丢帧、调度抖动和磁盘容量。估算不代表板端实测。
