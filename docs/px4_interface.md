# ESO 与 PX4 接口契约

## 版本范围

下表沿用 Dragonfly 仿真基线 PX4 v1.16.2。机载分支 `f744eb5` 的 PX4 v1.18.0 C1 将位置和飞行状态分别替换为 `/fmu/out/vehicle_local_position_v1` 与 `/fmu/out/vehicle_status_v4`。另外六路名称相同，`ControlAllocatorStatus` 还需检查 `motor_stop_mask` 和 `actuator_group_preflight_check_active`。八份消息定义必须整套匹配。C1 只运行模式 0，编译时去掉全部飞控输入发布器。以下主动输出条目描述未来允许的边界。

模式 0 检查五路基本输入，额外三路有效位单独回显。指定 Dragonfly 仿真配置的影子模式要求八路全有效。飞行状态的独立 750 ms 超时仅适用于 v1.18 C1 模式 0 和 v1.16.2 指定模型的模式 1。位置、姿态、角速度、参考和原生设定值默认 200 ms，分配状态 250 ms。影子时钟随位置样本配对，重复的仿真时刻不延长有效期。[版本和回放](dragonfly_migration.md)记录限制及依据。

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

## 模式所有权

| 模式 | ESO 行为 | 输出所有权 |
|---:|---|---|
| 0 原生 | 只监测数据，不发布合力或力矩 | PX4 原生控制器 |
| 1 影子 | 运行算法和记录，不发布合力或力矩 | PX4 原生控制器 |
| 2 有限补偿 | 经许可后发布严格限幅的修正合力和力矩 | ESO 控制律，PX4 分配 |
| 3 完整控制 | 经许可后发布完整 PreGME 合力和力矩 | ESO 控制律，PX4 分配 |

模式 2 和 3 只有在数学核心完成、输出硬开关开启、所有输入新鲜有效且 PX4 仲裁契约通过验证后才允许进入。任一条件失败都立即停止 ESO 控制输出，由 PX4 执行预配置的原生回退。

含占位参数时默认拒绝模式 2/3；未来只有显式 SITL 许可和仿真时钟证明同时成立时才允许仿真例外，HIL 与实机不允许例外。
