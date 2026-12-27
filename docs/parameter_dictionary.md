# 参数字典

## 运行时参数

| 参数 | 类型/范围 | 默认值 | 热更新 | 非法行为 |
|---|---|---:|---|---|
| `mode` | 整数 0-3 | 0 | 允许 | 拒绝更新，保留原值 |
| `enable_control_output` | bool | false | 允许 | 拒绝更新 |
| `status_rate_hz` | 1-100 Hz | 50 | 禁止 | 启动失败 |
| `state_timeout_ms` | 20-1000 ms | 200 | 禁止 | 启动失败 |
| `allocator_timeout_ms` | 20-1000 ms | 250 | 禁止 | 启动失败 |
| `allow_placeholder_in_sitl` | bool | false | 禁止 | 启动失败 |
| `simulation_clock_timeout_ms` | 20-1000 ms | 200 | 禁止 | 启动失败 |
| `simulation_time_tolerance_ms` | 10-1000 ms | 100 | 禁止 | 启动失败 |

所有 `topics.*` 和 `fixture.*` 参数只允许启动时设置。定时器读取缓存，不在实时路径调用 ROS 参数发现。
任一非默认参数集只要包含标识或数值，就必须同时提供 ID、SHA-256 和与哈希前缀一致的水印；仅把 `has_placeholder` 改为 `false` 不能绕过完整性校验。

## 主题参数

固定八路 PX4 输入，名称见 `uorb_contract.md`。主题名必须为非空绝对 ROS 名称。论文、SITL、HIL 和实机参数集不得通过改主题接入真值。

## Fixture 参数

`m2_fixture.yaml` 是公式和黄金向量使用的独立 ROS 参数集，不属于论文事实，也不属于实机标定：

- `fixture.has_placeholder=true`
- `fixture.id=m2_fixture_v1`
- `fixture.parameter_set_sha256` 为规范化参数和元数据的 SHA-256
- `fixture.watermark=FIXTURE:m2_fixture_v1:072d67e9ccfb`，并与哈希前缀自动交叉校验
- `fixture.body_mass_kg=5.40`、`arm_mass_kg=2.32`、`wheelbase_m=0.90` 来自论文
- 合成对角惯量为 `[0.48,0.48,0.70] kg·m²`
- 位置/姿态周期均为 0.01 s，允许测试区间 0.005-0.02 s
- 期望姿态导数滤波截止频率为 20 Hz

自洽校验使用 `k=sqrt(I/m_B)`，三个轴必须处于 0.1-0.4 m。任一 placeholder 存在时状态主题必须置位并发布 fixture ID、哈希和水印。

## 论文参数与实机参数

- `paper_default.yaml` 只保存论文事实、公式判读、缺参和勘误，不得被 SITL/实机调参覆盖。
- `m2_fixture.yaml` 允许占位，只能用于 M2/M3 和经双重证明的 M8 SITL。
- `quadrotor_hw` 将来保存测量值；任何替换必须保留单位、坐标、来源、不确定度和替换日期。
- 标准重力可作为永不变化的物理常量进入代码；质量、惯量、几何、性能和限幅不得用宏固化。

## 影子 ESO 参数

`config/shadow_x500.yaml` 使用 x500 仿真标定和带水印的 `fixture.*` 质量、惯量及周期。以下参数均为启动期参数。默认机载配置的影子算法保持关闭。

| 参数 | 单位和范围 | 默认 |
|---|---|---|
| `shadow.enabled` | 布尔值，开启时必须提供合法的带水印参数集 | false |
| `shadow.match_tolerance_ms` | ms，正整数，且不大于输入超时 | 60 |
| `shadow.input_timeout_ms` | ms，最大 1000 | 150 |
| `shadow.thrust_n_per_unit`、`shadow.torque_nm_per_unit` | N／归一化单位和三轴 N·m／归一化单位，均为正 | 0，未提供 |
| `shadow.position.alpha`、`shadow.attitude.alpha` | 三轴，s⁻¹，均为正 | 全 0，未提供 |
| `shadow.position.epsilon`、`shadow.attitude.epsilon` | 三轴，各轴介于 0 和 1 之间 | 全 0，未提供 |
| `shadow.eso.w`、`shadow.eso.d` | 变增益参数，分别要求大于 0 和不小于 0 | 0 和 −1，未提供 |

x500 影子配置哈希覆盖去掉哈希值和水印后的整个 ROS 参数表，按排序后的紧凑 JSON 计算 SHA-256。近悬停标定的实测误差见 [T10 校核](m5_t10_report.md)。

## x500 SITL 有限补偿

`bounded.enabled` 默认为 false。`bounded.gain` 为启动期无量纲系数，默认 0.35，启用时范围为 [0, 0.35]。模式 2 复用 T10 影子标定，并要求 `use_sim_time`、`allow_placeholder_in_sitl`、推进中的仿真时钟和 PX4 专用分配反馈同时有效。专用配置 `config/bounded_x500.yaml` 默认启动模式 0、关闭控制输出。PX4 本地的独立限幅表和故障时序见 [M6 验收](m6_t11_report.md)。

### 模式 3 持续限幅保护

`full_control.clip_duration_ms` 为启动时整数参数，x500 SITL 取 500 ms。滚转、俯仰、偏航和正总推力分别比较归一化需求与配置幅值上限；逐轴裁剪后的力矩绝对值之和再与 `min(T, 1-T)` 比较。仅严格超界时计时，每个条件按新角速度样本的 PX4 微秒时间独立累积；该条件恢复或控制会话重置时清零。首次达到持续门限的候选拍停发并锁存。变化率限制仅记录诊断。模式 3 的 PX4 分配残差独立按新分配报告时间判断，任一分量绝对值大于 0.05 持续至少 250 ms 时停发并锁存。

`/eso/pregme/full_limits` 按控制样本记录物理需求、归一化原始需求、最终候选、逐条件标志和发送结果。两个四维向量均依次为 FRD 滚转、俯仰、偏航、正总推力。触发拍的 `sent=false`；状态和安全事件的 `fault_flags` 记录退出原因。
## 阶段 4 输入时间配对补充

`full_control.input_match_tolerance_us`：启动期整数参数，默认 60000 μs，范围 `(0, 150000]`。模式 3 的位置测量年龄、姿态历史和分配器已采用输入均须在此窗口内；历史积分区间也检查覆盖与年龄。超窗时以 `FAULT_OBSERVER_TIMING`（bit 27）停止输出并锁存，沿用阶段 3 的降落移交。该阈值约束的是 ESO 输入可用性，不替代独立的 250 ms 分配残差保护。

完整控制配置有效时，新角速度消息到达后触发控制；独立 100 Hz 墙钟定时器保留超时和安全检查，相同控制拍不重发。`status_rate_hz` 仅控制状态诊断发布；边界故障状态立即发布。模式 3 的逐拍 `FullControlPairing` 与 `FullControlLimits` 不受该诊断频率限制。模式 0／1／2 未配置完整控制时保留原调度频率。

## 阶段 5：模式 3 配置哈希与诊断参数补充

- `config/sitl_x500.yaml` 绑定独立夹具身份 `fixture.id=sitl_x500_v1`、`fixture.has_placeholder=true`、规范化 JSON 参数集摘要 `fixture.parameter_set_sha256=42f828ab4137969844eb4d7c7c1bb9afc7d2e2ab90afccd0a12fb49171d0c0de` 与水印 `FIXTURE:sitl_x500_v1:42f828ab4137`。其物理质量与对角惯量与 `shadow_x500.yaml`、`bounded_x500.yaml` 完全一致，合并生成 `paired_x500_t13` 时保持配对哈希规则不变。测试脚本派生修改运行配置（如收紧限幅 `limited`、状态频率对照或叠加 `sitl_x500_hover.yaml`）时，由 `tools/profile_hash.py` 自动重算真实 SHA-256 与水印，并在回放时与 `PregmeStatus` 逐帧核对。
- `diagnostics.sensor_combined_topic`：启动期字符串参数，默认值 `/fmu/out/sensor_combined`，必须为非空绝对 ROS 话题名，运行期禁止热更新。仅用于机载只读比力诊断，不计入八路正式闭环门禁话题。
- `hover_handover.enabled`：启动期布尔参数，默认值 `false`，运行期禁止热更新；仅在已标定的 x500 SITL 悬停接管专项配置中显式开启。

## M9-D0 / P1 硬件接口 v1

本节只适用于独立目标 `pregme_hardware_shadow`。入口为 [px4_v118_shadow.yaml](../config/px4_v118_shadow.yaml) 的 `pregme_control.ros__parameters`。保留 [原配置](../config/px4_v118_readonly.yaml) 和 SITL 参数语义。名义约 1.7 kg、0.45 m 只描述研究对象。模板数值 0 表示未提供，不能当作实测结果。没有机械臂质量项或 x500 回填。

| 顶层键 | 类型和约束 | 变更 |
|---|---|---|
| `mode` | int64，默认 0。仅完整有效标定可选 1 | 只允许一次提交这个键，切换后清空估计和历史 |
| `enable_control_output`、`use_sim_time` | bool，必须为 false | 只读 |
| `hardware` | 以下固定键映射，禁止未知键、缺项和运行期覆盖 | 启动时一次性读取 |

硬件表各键都位于 `hardware.` 下。浮点量必须写为 ROS double（如 `1.0`），同类数组写为一维 double[]。向量均按 x、y、z 排列。所有数值必须有限。

| 键 | 类型、单位与校验 |
|---|---|
| `schema` | int64，固定 1。字段、单位、坐标或规范化规则不兼容时须升版 |
| `identity` | string。原样模板为 `unverified`，只允许 Mode 0。P1 完整实测集为 `measured_frd`。硬件入口拒绝 `synthetic_test_only` |
| `version` | string，非空、非 unset 的 P1 标定版本，建议带机体编号和测量日期 |
| `source` | string，`measurement:` 加可追溯测量记录标识。P1 应保存原始记录和设备、工况、拟合范围、处理方法 |
| `accuracy` | string，非空、非 unset。记录各组数值的不确定度、单位和置信水平，或给出对应精度表的稳定标识 |
| `parameter_set_sha256` | string，64 位小写十六进制。只允许原样未标定模板使用 unset |
| `mass_kg`、`diagonal_m` | 两个正 double。装齐任务载荷的整机质量、对置电机轴心间距 |
| `cg_frd_m` | 3 个 double。原点为四个桨轴在电机安装平面内的几何中心，前右下为正，指向整机质心 |
| `inertia_cg_frd_kg_m2` | 9 个 double，质心处 FRD 惯量矩阵按行展开，含实际矩阵非对角元素。严格对称、正定，最大主惯量不得超过另两项之和，不使用夹具回转半径范围 |
| `thrust_n_per_unit` | 正 double，N/归一化单位。作用于原生 FRD 推力，向上为负 z |
| `torque_nm_per_unit` | 3 个正 double，N·m/归一化单位，滚转、俯仰、偏航顺序。力矩须已折算到上述质心 |
| `position_alpha`、`attitude_alpha` | 各 3 个正 double，s⁻¹ |
| `position_epsilon`、`attitude_epsilon` | 各 3 个 double，严格在 (0,1) 内 |
| `w`、`d` | 共享变增益参数，double，w > 0、d ≥ 0，沿用原 ESO 定义 |
| `match_tolerance_us` | int64，测量端点减配对源戳的最大微秒差，默认 60000，正且不大于 input_timeout_us |
| `input_timeout_us` | int64，默认 150000，最大 200000。Mode 1 位置、姿态、角速度、推力、力矩和各自历史的总时龄上限 |
| `min_dt_us`、`max_dt_us` | int64，默认 2000、50000。0 < min < max ≤ input_timeout_us。两通道分别按自身采样差积分，边界包含在内 |

四个分母用于从 PX4 归一化量反算物理量。轴距、质心用于描述标定基准，不在论文公式内另加力臂项。P1 应先把惯量和力矩变换到同一质心与 FRD 坐标系。程序验证配置结构、数值和摘要，无法证明测量质量、数据来源真实性或分母适用的转速、电压范围。

### P1 摘要与诊断

1. 复制模板到新的 P1 工作文件，保留 Mode 0 和两个 false。完整填写硬件表，记录标定版本、来源和精度。禁止把测试样例改名作为实测值。
2. 对 `hardware` 映射去掉 `parameter_set_sha256`。各 double 及数组元素转 IEEE 754 binary64 大端字节的 16 位小写十六进制字符串，整数和字符串保持类型。对键排序后以紧凑 UTF-8 JSON 编码，不转义非 ASCII，计算 SHA-256。模式是独立的运行状态，固定安全开关由程序强制检查。可用 `python3 -B tools/profile_hash.py --hardware P1.yaml` 只读打印摘要。此命令不验证标定质量，也不写文件。
3. 在 P1 文件内填入摘要。C++ 从 ROS 最终生效值独立复算，任何有效数值或元数据变化都要求重新计算。读取时检查 `fixture_id`、`parameter_set_sha256` 及 `fixture_watermark`（身份、版本、摘要前 12 位，以冒号连接）。硬件实测身份要求 `has_placeholder=false`。
4. `input_valid` 表示输入门控状态。读取 ESO 还要同时满足 Mode 1、零故障、相应 `*_eso_timestamp_sample` 非零和状态 0 或 1。0 表示初始化，dt 为零。只有状态 1 且 dt 正才证明有积分。状态 7 或零采样戳一律无效。控制算法就绪位从不置位。测试身份和无标定模板不能形成实机观测证据。
