# Tri M1 原生信号与只读接口

以 `/mnt/e/subjects/PX4-Autopilot-Tri` 的 `tri-restore` 实际文件为准，含 [M0](../tri_m0_baseline_manifest.md) 冻结的未提交和未跟踪文件。只覆盖 v1.16.0、11002、`CA_AIRFRAME=16`、原生 POSCTL 路径。`ESO-simple-quadcopter` 的 FRD 推力约定不移植。共用算法见 [公式表](formula_traceability.md)，配置见 [参数字典](parameter_dictionary.md)。

## 从生产者到消费者

1. `11002_tri_vector:10` 设分配器默认值，`TriVectorConfig.hpp` 在启动时读参数。`PositionControl.cpp:225–233,256–304` 在 Tri 分支构造 NED 推力并写入姿态设定值。`mc_att_control_main.cpp:318,363` 和 `MulticopterRateControl.cpp:234–270` 沿用 `thrust_body` 字段，字段名及通用消息注释不足以判定坐标。
2. `ControlAllocator.cpp:405–432,451–471,621–647` 以力矩更新触发并读取最新推力。内部顺序为 FRD 力矩再 NED 推力。`ControlAllocationTriVector.cpp:65–143` 在 NED 施加尺度和正 Z 截断，以 `Rᵀ` 转机体分配，回代合力再以 R 转 NED，力矩始终为 FRD。残差为归一化指令减去分配回代值，不能当作实测外扰。
3. `tri_position_known_input` 对 `u=(x,y,z)` 计算 `24.5·(x,y,min(z,0))+(0,0,9.80665)` m/s²。`tri_torque_frd_nm` 逐轴乘 `(38,38,25)` N·m。不再旋转推力，不从指令扣残差。离线 `SixAxes` 则先推力 `−T_vec/(8·24.5)`，后力矩除三轴尺度。该顺序与分配器内部相反，禁止按存储顺序互拷。8 kg 仅为分配器常量。
4. `TriNativeControlObservation` 将 NED 推力、FRD 力矩、同系残差、两路采样戳及分配发布时间分开。默认戳为 0，不能作有效快照。与旧 `NativeControlObservation` 无隐式转换。`TriInput` 存 NED 原始推力、残差和换算值，`PregmeStatus` 存 FRD 力矩、残差及原始参考，两个 FRD 推力字段固定 NaN。无效时换算值全部 NaN，原始字段只供按戳诊断。

## 八路接收

下表为 `topics.*` 的后缀和固定的 `/fmu/out/` 后缀。使用 `px4_msgs/msg`、`SensorDataQoS`，S 表示 `timestamp_sample`，T 表示 `timestamp`，均为 µs。时间上限按稳态接收时间，含端点。版本和序列化大小见 M0 八路表，原树仅导出前三路，其余依赖 M0 独立 DDS 补丁构建。

|参数后缀|主题后缀 / 类型|戳 / 默认 ms|消费字段与判据|
|---|---|---|---|
|local_position|vehicle_local_position / VehicleLocalPosition|S / 200|NED xyz、vxyz，m、m/s，六值有限且 xy、z、v_xy、v_z 有效。估计器加速度不作参考|
|attitude|vehicle_attitude / VehicleAttitude|S / 200|`q` 为 FRD → NED 的 wxyz，四值有限，模平方在 [0.81,1.21]。保持门控，不参与 Tri 推力转换|
|vehicle_status|vehicle_status_v1 / VehicleStatus|T / 750|`nav_state=POSCTL`，记录解锁状态，failsafe 禁止影子。退出 POSCTL 作废参考、推力、力矩|
|angular_velocity|vehicle_angular_velocity / VehicleAngularVelocity|S / 200|xyz 为 FRD rad/s，三轴有限|
|allocator_status|control_allocator_status / ControlAllocatorStatus|T / 250|`unallocated_thrust` NED、`unallocated_torque` FRD 均有限，两个 setpoint_achieved 为真，handled_motor_failure_mask 为 0|
|reference|vehicle_local_position_setpoint / VehicleLocalPositionSetpoint|T / 200|`x,y,z,vx,vy,vz,acceleration[3]` 为 NED m、m/s、m/s²，yaw、yawspeed 为 rad、rad/s。此处不消费其 thrust 字段|
|native_thrust|vehicle_thrust_setpoint / VehicleThrustSetpoint|S / 200|xyz 为 NED 归一化推力，各轴有限且在 [−1,1]|
|native_torque|vehicle_torque_setpoint / VehicleTorqueSetpoint|S / 200|xyz 为 FRD 归一化力矩，各轴有限且在 [−1,1]|

**身份限制。** 这八路没有 `CA_AIRFRAME` 的权威运行回读。配置名、主题、消息类型和 POSCTL 都不能单独证明分配器身份。接受 Tri 物理解释前，须另有同次启动的构建标识、机型、参数及分配器运行记录。身份未知或矛盾时仅保留原始数据，不签发运行验收，不自动按 FRD 重解释。当前节点仅检查显式配置、话题、模式和数据，未实现自动身份鉴别。

## 水平移动与重锁

默认 `MPC_POS_MODE=4` 对应 ManualAcceleration。`StickAccelerationXY.cpp:202–221` 在内部速度设定模平方大于 `FLT_EPSILON` 且原先已锁定时同时清空水平位置，可用有限速度反馈避免跳变。速度设定回落且未锁定时以当时位置重锁。`PositionControl.cpp:285–286` 保留位置参考缺失。停杆、制动与重锁可能分属不同样本。**双 NaN 可能是正常未控轴，不能据此断定飞行意图，也不能据此生成位置误差。**

`classify_tri_reference(PositionReference)` 仅判字段形态，上游另验身份、时间、新鲜度和模式。优先级从上到下。`TriContract` 覆盖三类、X/Y 的 4×4 组合、其他九个标量在两种水平状态下逐一注入 NaN 和正负无穷。

|条件|返回值|跟踪与观察预期|
|---|---|---|
|T=0，或 z、任一速度、加速度、偏航、偏航速率不有限|`Invalid`|拒绝。零戳由时间层先拦截|
|X/Y 均有限，其余有效|`Complete`|允许进入其余检查。恢复须使用新目标，不继承旧误差|
|X/Y 同为 NaN，其余有效|`HorizontalPositionUnset`|保留速度和加速度原值供诊断，禁止位置跟踪。即使水平速度为零仍等有限重锁|
|单轴缺失、任一无穷或混合异常|`Invalid`|拒绝，不推断为正常移动|

**现行运行行为保持不变。** 新分类器供离线契约检查，未接入 `on_reference`，不新增消息字段。节点对后两类及其他非有限参考均清除参考有效位，报告 `FaultReference ∣ FaultNonFinite = 2304`，停止影子，不用零、测量值、前值或速度积分补位。模式 0/1 均要求完整八路。完整参考和新鲜输入重新齐备后，模式 1 从新速度初始化，首拍 dt 和创新为零，禁止跨缺口积分。等待配对时可短暂出现 `observer_timing`。如需在移动中连续观测，须另行审查参考完整性与观测许可的解耦。

## 时间、故障与所有权

- 每路独立递增。重复丢弃且不续期，零戳或倒退触发时间故障并停止影子。状态 T 倒退重建 PX4 时间纪元，清空旧路缓存，等待新数据。不得用 ROS 墙钟或状态发布频率积分。
- `xy/z/vxy/vz_reset_counter`、`quat_reset_counter` 首样建基准，后续变化作为 EKF 重置事件撤销有效性并重新初始化。故障切换经 `SafetyEvent` 记录，不能靠重复帧恢复。超时、非有限、分配异常、时钟失配或模式退出均不得延续旧估计。
- 隔离影子使用仿真时钟配对，按位置 S 从推力历史选时间不晚于该样本的最近值，差 ≤60 ms，接收年龄 ≤150 ms。无匹配则该路失效。位置步长在 [1,150] ms，首次仅初始化。姿态 ESO 未初始化，时间为 0。实测控制周期未知。
- 模式 0 只读，模式 1 仅隔离位置影子。只发布业务主题 `/eso/pregme/{status,safety_event,tri_input}`，不得创建任何 `/fmu/in/` 发布器，不使用仿真真值。六电机六舵机及分配权归 PX4。`algorithm_ready()` 保持 false，主动模式拒绝。验收数据详见 [报告](../tri_m1_acceptance.md)。
