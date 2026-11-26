# ESO 与 PX4 接口契约

## 输入

| PX4 主题 | 用途 | 必要检查 |
|---|---|---|
| `/fmu/out/vehicle_local_position` | NED 位置、速度、加速度 | 有效位、样本时间、位置和速度重置计数 |
| `/fmu/out/vehicle_attitude` | FRD 到 NED 的 Hamilton 四元数 `wxyz` | 有限、归一化、样本时间、重置计数 |
| `/fmu/out/vehicle_angular_velocity` | FRD 机体系角速度 | 有限、样本时间和陈旧判定 |
| `/fmu/out/vehicle_status_v1` | 解锁、导航状态和 failsafe | 模式许可、时间纪元与降级依据 |
| `/fmu/out/control_allocator_status` | 分配达成、残差和故障掩码 | 输出许可与异常记录 |
| `/fmu/out/vehicle_local_position_setpoint` | PX4 当前 NED 参考 | 影子参考与后续控制接口 |
| `/fmu/out/vehicle_thrust_setpoint` | PX4 原生归一化 FRD 推力 | 位置 ESO 已知输入与影子对照 |
| `/fmu/out/vehicle_torque_setpoint` | PX4 原生归一化 FRD 力矩 | 姿态 ESO 已知输入与影子对照 |

PX4 v1.16.2 的 DDS 配置必须显式发布 `vehicle_angular_velocity`。ESO 不使用 `/dragonfly/truth` 或任何 groundtruth 主题。

uORB 名 `vehicle_status` 的消息版本为 1，因此 ROS 2 传输主题带 `_v1` 后缀。逐流时间戳、重复/倒退、PX4 重启和 EKF reset 的完整语义见 [uORB/DDS 冻结契约](uorb_contract.md)。

## 输出

| PX4 主题 | 用途 |
|---|---|
| `/fmu/in/offboard_control_mode` | 声明由外部提供合力与力矩的控制模式 |
| `/fmu/in/vehicle_thrust_setpoint` | FRD 机体系归一化推力设定值 |
| `/fmu/in/vehicle_torque_setpoint` | FRD 机体系归一化力矩设定值 |
| `/fmu/in/vehicle_command` | 必要且经过状态检查的模式命令 |

禁止 ESO 发布 `/fmu/in/actuator_motors` 和 `/fmu/in/actuator_servos`。

## 四旋翼分配契约

- PX4 使用标准 `control_allocator` 多旋翼 effectiveness，基线参数为 `CA_AIRFRAME=0`、`CA_ROTOR_COUNT=4`、`CA_METHOD=2`。
- 欠驱动平台只直接实现机体 Z 轴总推力与三轴力矩；`vehicle_thrust_setpoint` 的机体系 X/Y 分量不属于可独立实现的控制自由度。
- 水平位置控制必须通过期望姿态改变总推力方向，不得把任意六维合力/力矩作为四旋翼可实现集合。
- 四路电机的编号、位置、旋向、推力系数、反扭矩系数和饱和状态由 PX4 参数与台架测试冻结，ESO 不维护第二份执行器映射。
- `control_allocator_status` 的分配残差和饱和状态继续参与 ESO 输出许可判断。

## 模式所有权

| 模式 | ESO 行为 | 输出所有权 |
|---:|---|---|
| 0 原生 | 只监测数据，不发布合力或力矩 | PX4 原生控制器 |
| 1 影子 | 运行算法和记录，不发布合力或力矩 | PX4 原生控制器 |
| 2 有限补偿 | x500 SITL 独立发布 Z 推力与三轴力矩增量 | PX4 原生四环，分配器入口叠加一次 |
| 3 完整控制 | 经许可后发布完整 PreGME 合力和力矩 | ESO 控制律，PX4 分配 |

模式 2 和 3 只有在数学核心完成、输出硬开关开启、所有输入新鲜有效且 PX4 仲裁契约通过验证后才允许进入。模式 2 停发增量后由 PX4 限速退零，原生位置 Offboard 继续工作。模式 3 停发后使用 PX4 的 Offboard 丢失保护。

含占位参数时默认拒绝模式 2/3；未来只有显式 SITL 许可和仿真时钟证明同时成立时才允许仿真例外，HIL 与实机不允许例外。

模式 3 还订阅 `/fmu/out/vehicle_control_mode` 和 `/fmu/out/vehicle_land_detected`。前者确认 PX4 只启用分配且关闭原生控制环，后者用于起飞时复位 ESO。模式 3 预备阶段只发布心跳。确认 Offboard 且解锁后，按推力、力矩顺序写入。T12 的 x500 配对模式下两路均可唤醒分配器，只有相同控制采样时刻的完整指令对才生成新的电机指令及分配反馈。接管窗口短暂保留上一次健康分配状态，首条指令之后恢复分配状态超时检查。完整控制的内置轨迹、归一化和测试方法见 [x500 SITL](sitl_x500.md)。


模式 2 使用 `eso_interfaces/PregmeCorrection` 和 `eso_interfaces/PregmeAllocation`。前者从 `/fmu/in/pregme_correction` 仅传递补偿量，后者在 `/fmu/out/pregme_allocation` 回报同一分配周期内的原生值、最终值、会话和渐变比例。两路 ESO 读取最终设定值并按样本时间作因果匹配。原生位置 Offboard 心跳与轨迹由任务客户端提供。进入条件、硬限幅和退零时序见 [M6／T11 验收](m6_t11_report.md)。

模式 3 的配对、发布所有权和故障时序见 [M7／T12 验收](m7_t12_report.md)。
