# Tri M1 参数字典

以 v1.16 构建的 `pregme_control_node.cpp`、`runtime_config.cpp`、`shadow_profile.cpp` 和实际安装的 YAML 为准。`config/parameter_schema.yaml` 描述多平台通用范围，Tri 的有效域按下表收紧。方括号含端点，单值表示上下界相同。浮点输入一律要求有限。未给出物理上界的量不虚构机型限值。

## ROS 2 声明

默认从 [机载配置](../../config/onboard_default.yaml) 启动。仅 `mode` 和 `enable_control_output` 有运行时参数回调许可，仍受 Tri 联合校验。其余启动时固定。类型、范围、摘要、通道或组合不符时拒绝启动或拒绝整次参数变更，不以其他机型回退。

|名称|ROS 类型|默认|Tri 允许范围、单位及条件|
|---|---|---|---|
|`px4_interface`|string|`tri_vector_ned_v1`|仅该值。`dragonfly_frd` 属另一配置，不能自动推断|
|`mode`|integer|0|普通配置仅 0，隔离影子配置 [0,1]，切换重置影子。通用枚举 2、3 拒绝|
|`enable_control_output`|bool|false|仅 false|
|`use_sim_time`|bool|false|ROS 时钟参数，普通配置仅 false，影子配置仅 true|
|`allow_placeholder_in_sitl`|bool|false|仅 false|
|`status_rate_hz`|double|50.0|[1,100] Hz，仅诊断定时|
|`state_timeout_ms`|integer|200|[20,1000] ms，加载本影子配置时至少 150|
|`allocator_timeout_ms`|integer|250|[20,1000] ms|
|`simulation_clock_timeout_ms`|integer|200|[20,1000] ms，影子时钟停滞检查|
|`simulation_time_tolerance_ms`|integer|100|[10,1000] ms，仿真时间匹配|
|`shadow.profile`|string|`none`|`none` 或 `tri_vector_ned_v1`，与下项成对|
|`shadow.parameter_set_sha256`|string|`none`|`none` 或下方摘要，不允许只设其一|
|`topics.local_position`|string|`/fmu/out/vehicle_local_position`|固定|
|`topics.attitude`|string|`/fmu/out/vehicle_attitude`|固定|
|`topics.angular_velocity`|string|`/fmu/out/vehicle_angular_velocity`|固定|
|`topics.vehicle_status`|string|`/fmu/out/vehicle_status_v1`|固定，带版本|
|`topics.allocator_status`|string|`/fmu/out/control_allocator_status`|固定|
|`topics.reference`|string|`/fmu/out/vehicle_local_position_setpoint`|固定|
|`topics.native_thrust`|string|`/fmu/out/vehicle_thrust_setpoint`|固定|
|`topics.native_torque`|string|`/fmu/out/vehicle_torque_setpoint`|固定|

八路同时校验声明名和 ROS 重映射后名称。`vehicle_status` 两种模式的 750 ms 上限为编译常量。[时间与事件契约](uorb_contract.md) 定义各戳和超时行为。

以下为实际 `fixture.` 前缀的声明后缀，不能通过填写非默认值为 Tri 提供伪实测参数。零为未提供的哨兵。运行时由影子加载器产生的身份信息不写回这些输入参数。

|后缀|类型|默认及唯一允许值|单位|
|---|---|---|---|
|`has_placeholder`|bool|false|布尔|
|`id`、`parameter_set_sha256`、`watermark`|string|`none`|标识|
|`body_mass_kg`、`arm_mass_kg`|double|0.0|kg|
|`wheelbase_m`|double|0.0|m|
|`inertia_xx_kg_m2`、`inertia_yy_kg_m2`、`inertia_zz_kg_m2`|double|0.0|kg·m²|
|`expected_position_period_s`、`expected_attitude_period_s`、`minimum_period_s`、`maximum_period_s`|double|0.0|s|
|`desired_attitude_derivative_cutoff_hz`|double|0.0|Hz|

## 隔离影子配置

[影子入口](../../config/shadow_tri_vector.yaml) 选 mode 1、仿真时钟、输出关闭。SHA-256 按 [Tri 模型](../../config/tri_vector_ned_v1.yaml) 原始字节紧接 [论文参数](../../config/paper_default.yaml) 原始字节计算，冻结为 `1631a7e3e4c0f310f57d6f081d108aa4b1414e0eb138ddfc6652281aeea4a1f0`。标识 `FIXTURE:tri_vector_ned_v1:1631a7e3e4c0`。该值证明文件组合，不能证明运行机型。

|模型 YAML 键|类型|冻结值|联合校验|
|---|---|---|---|
|`profile`|string|`tri_vector_ned_v1`|与接口及影子名一致，论文 `formulas_frozen=true`|
|`accel_scale_m_s2`|double|24.5|m/s²，与 Tri 编译常量一致|
|`torque_scale_frd_nm`|double[3]|[38,38,25]|FRD N·m，逐轴一致|
|`minimum_period_s`、`maximum_period_s`|double|0.001、0.15|s，正数有序，两端可取|
|`match_tolerance_ms`|integer|60|[1,input_timeout_ms] ms|
|`input_timeout_ms`|integer|150|[20,min(1000,state_timeout_ms)] ms|

Tri 仅位置 ESO。姿态通道参数仍校验，惯量空矩阵仅标记缺失。无惯量时不得求角加速度。验证见 `RuntimeConfig`、`ShadowObserver`、`SampleHistory`、`test_tri_dds.py` 及 [验收报告](../tri_m1_acceptance.md)。

## 论文与占位值

下表为 `paper_default.yaml` 的标称值，不接受 ROS 动态覆盖。每组三元按 NED 或误差向量 xyz，单一标量注明逐轴时重复三次。物理量和初始化见 [公式表](formula_traceability.md)。

|键或两通道共同后缀|类型|位置 / 姿态标称值|定义域|
|---|---|---|---|
|`nominal_platform.quadcopter_mass_kg`、`robotic_arm_mass_kg`|double|5.40、2.32 kg|均 >0，仅论文|
|`nominal_platform.wheelbase_m`、`robotic_arm_workspace_radius_m`|double|0.90、0.38 m|均 >0，仅论文|
|`variable_gain.w`、`variable_gain.d`|double|0.5、5.0|论文均 >0，通用数值核另容许 d=0|
|`performance_envelope.rho_0_m/rho_inf_m`，姿态去掉 `_m`|double[3]|位置逐轴 3.0、0.05 m，姿态逐轴 0.4、0.06|ρ₀>ρ∞>0|
|`performance_envelope.l_s_inv`|double|1.0 / 1.0|>0 s⁻¹|
|`preset_error_trajectory.c`|double[3]|两通道逐轴 5|>0 s⁻¹|
|`eso.alpha_s_inv`|double[3]|逐轴 0.1 / 1.0|>0 s⁻¹|
|`eso.epsilon`|double[3]|逐轴 0.5 / 0.25|(0,1)|
|`control.k_diagonal`|double[3]|[3,3,3] / [12,12,10]|逐轴 >0 s⁻¹|
|`control.lambda_diagonal`|double[3]|[3,3,3] / [14,14,10]|逐轴 >0 s⁻¹|

论文未给实测 I、控制周期、饱和及微分实现。既有共用夹具使用对角 [0.48,0.48,0.70] kg·m²、10 ms 和 20 Hz 策略。仅供带水印的结构复核。Tri 整机质量、惯量、可行域和执行器动态仍须独立验证。未改论文、机载、影子或夹具参数。

## PX4 仲裁

仅静态核对整数 `SYS_AUTOSTART=11002`、`CA_AIRFRAME=16`、默认 `MPC_POS_MODE=4` 所代表的路径。前者为目标机型，后两项分别为分配器与本次水平解锁行为的前提。未读取在线参数，不新增或写入任何 PX4 参数。不同机型、控制任务或分配器必须重新核对。
