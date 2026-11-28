# M4 / T09 Codex 实施任务书：参数、状态主题与影子模式

> 交给 Codex 的方式：在仓库根目录 `/home/ubuntu/ESO-simple-quadcopter` 启动 Codex，首条指令写
> 「严格按 `docs/m4_t09_codex_task.md` 实施，先执行第 1 节的环境自检并把结果贴给我，
> 再按第 6 节顺序逐项实现。遇到与本文件冲突先停下报告。」
> 本文件是 M4 的唯一权威规格。

---

## 0. 交接基线（已由上一阶段实测确认）

| 项 | 状态 |
|---|---|
| HEAD | `9fa1788`（`03b px4-lib: add performance envelope and preset trajectory`） |
| 已完成 | M0 / M1 / **M2**（黄金数据）/ **M3**（C++ ESO 核心 + 包络 + 预设轨迹） |
| `pregme_core` | 26 个 gtest 全绿；两路黄金 1201 样本逐点对齐，`h`/innovation 偏差为 0，`Δ̂` 最大 `5.55e-17` |
| 全工作区 | 4 个包可构建；`colcon test` 44 tests 全绿（**必须先 source px4_msgs，见 1.2**） |
| Python 回归 | `pytest test/pregme -q` → **124 passed** |
| 黄金 CSV | `position_eso_v1.csv`=`04de6cc1…`、`attitude_eso_v1.csv`=`2b1bd645…`，均未改动 |
| `algorithm_ready()` | 仍为 `false`（正确） |
| 未提交 | `docs/m2_pr2_position_eso_plan.md`（历史文档，本任务不处理） |

M4 的目标不是写算法，而是**把已经验证过的 C++ 核心接到 ROS 节点上，只跑影子，一个字节都不写回 PX4**，
同时把参数、消息、日志、预算这四件容易返工的事情一次做对。

## 1. 开工自检（必须先跑，结果贴进交付）

### 1.1 依赖环境

```bash
cd /home/ubuntu/ESO-simple-quadcopter
source /opt/ros/humble/setup.bash
source /home/ubuntu/px4_ros2_ws/install/setup.bash     # 提供 px4_msgs，缺了下面一定失败
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test
colcon test-result --all --verbose                      # 期望 44 tests, 0 failures
```

**已知坑**：不 source `px4_msgs` 时，`pregme_control` 的 launch test 会报
`No module named 'px4_msgs'`。这不是 M4 要修的缺陷，但所有验证命令都必须带上面两行 source。

### 1.2 确认热状态

```bash
git status --porcelain=v1        # 期望只有 ?? docs/m2_pr2_position_eso_plan.md
git log --oneline -3             # 期望 9fa1788 / c99cb1f / 1bb7392
sha256sum test/pregme/data/position_eso_v1.csv test/pregme/data/attitude_eso_v1.csv
```

## 2. 必须先做的四个设计决策（推荐答案已给出，不要自行改）

### D1. ESO 的已知输入 `u` 用什么单位？

`pregme_core` 的 ESO 要求 `u` 与 `y` 同物理量纲：位置通道 `m/s²`，姿态通道 `rad/s²`。
PX4 给出的却是**归一化**控制量：

```
/fmu/out/vehicle_thrust_setpoint   xyz  归一化机体系推力（z 为油门归一化，悬停约 0.5）
/fmu/out/vehicle_torque_setpoint   xyz  归一化机体力矩（满量程与机型相关，消息里没有）
```

**推荐方案**：新增 `known_input_adapter`，用显式参数做换算，**不允许在代码里写魔法常数**：

```
u_v      = g*n - R*(T_vec/m_total)          式 (6)
T_vec[N] = thrust_normalized_frd * (m_total*g / thrust_hover_normalized)
u_omega  = I^-1 (tau - omega x (I omega))   式 (13)
tau[N·m] = torque_normalized_frd * torque_full_scale_n_m
```

- 换算参数全部标记 `placeholder`，并在状态消息里带 `fixture_watermark`；
- 报告里必须写明"Δ̂ 的物理量纲依赖占位换算，M5 校核前不作为物理结论"；
- 换算模块必须有独立单测（归一化→物理、零油门、负轴、非法参数）。

### D2. 影子模式跑多少算法？

**只跑两路 ESO + innovation/Δ̂ + dt**。包络、β、滑模、误差、限幅补偿**留给 M6/M7**：
它们要么依赖控制律（式 8/9/15–21）才成立，要么依赖"模式进入时刻"的初值捕获，
现在做会在 M6 返工。

### D3. `PregmeStatus` 加哪些字段？

只加本阶段真正会填的字段（见第 4 节），不要一次性把 M6/M7 的控制量字段全加上——
加了不填的字段比没有字段更容易误导人。控制量字段已有 `thrust_setpoint_frd`/`torque_setpoint_frd`，
在 M4 恒为零并注释说明。

### D4. 状态发布与输入回调的关系？

**两路独立**：ESO 在输入回调（100 Hz）里更新；状态消息在 50 Hz 定时器里读缓存快照发布。
禁止在回调里直接 publish，也禁止在定时器里重算 ESO。

## 3. 参数设计

### 3.1 铁律：不要改 `config/m2_fixture.yaml`

`m2_fixture.yaml` + `m2_fixture_metadata.yaml` 被 `config_contract.py` 做规范化哈希，
并作为 `FIXTURE:m2_fixture_v1:072d67e9ccfb` 水印被 M2/M3 的黄金清单引用。
**改它 = 水印失效 = M2 pytest 与 M3 黄金测试全红。**

新增参数放**新文件**：`config/shadow_default.yaml`，结构：

```yaml
pregme_control:
  ros__parameters:
    mode: 1                          # 影子模式
    enable_control_output: false     # 恒为 false（模式 1 下即使写 true 也无效）
    status_rate_hz: 50.0
    state_timeout_ms: 200
    allocator_timeout_ms: 250
    allow_placeholder_in_sitl: false
    simulation_clock_timeout_ms: 200
    simulation_time_tolerance_ms: 100

    fixture:                          # 沿用 m2_fixture 的物理量，但本文件自带一份快照
      has_placeholder: true
      id: shadow_m4_v1
      parameter_set_sha256: <本文件规范化哈希>
      watermark: FIXTURE:shadow_m4_v1:<前 12 位>
      body_mass_kg: 5.40
      arm_mass_kg: 2.32
      wheelbase_m: 0.90
      inertia_xx_kg_m2: 0.48
      inertia_yy_kg_m2: 0.48
      inertia_zz_kg_m2: 0.70
      expected_position_period_s: 0.01
      expected_attitude_period_s: 0.01
      minimum_period_s: 0.005
      maximum_period_s: 0.02
      desired_attitude_derivative_cutoff_hz: 20.0

    eso:                              # 论文参数，来自 config/paper_default.yaml
      position:
        alpha: [0.1, 0.1, 0.1]
        epsilon: [0.5, 0.5, 0.5]
      attitude:
        alpha: [1.0, 1.0, 1.0]
        epsilon: [0.25, 0.25, 0.25]
      variable_gain:
        w: 0.5
        d: 5.0

    known_input:                      # 占位换算，M5 校核
      thrust_hover_normalized: 0.5
      torque_full_scale_n_m: [0.9, 0.9, 0.5]
```

### 3.2 参数清单（`RuntimeConfig` 与 `declare_parameters()` 同步新增）

| 参数名 | 类型 | 单位 | 范围 | 默认 | 运行期可改 |
|---|---|---|---|---|---|
| `eso.position.alpha` | double[3] | s^-1 | >0 | 全 0（未提供） | 否 |
| `eso.position.epsilon` | double[3] | — | (0,1) | 全 0 | 否 |
| `eso.attitude.alpha` | double[3] | s^-1 | >0 | 全 0 | 否 |
| `eso.attitude.epsilon` | double[3] | — | (0,1) | 全 0 | 否 |
| `eso.variable_gain.w` | double | — | >0 | 0.0 | 否 |
| `eso.variable_gain.d` | double | — | >=0 | -1.0（哨兵） | 否 |
| `known_input.thrust_hover_normalized` | double | — | (0,1] | 0.0 | 否 |
| `known_input.torque_full_scale_n_m` | double[3] | N·m | >0 | 全 0 | 否 |

- 默认值必须是"未提供"哨兵，**不能**用论文值兜底（防止静默用错参数）；
- `validate_runtime_config()` 复用 `pregme_core` 的 `pregme::is_valid(EsoConfig)`，
  不要在两处写两套规则；
- `parameter_schema.yaml` 同步新增这些键（type/unit/min/max/default/mutable），
  `config_contract.py` 增加"schema 声明的键必须与 `declare_parameters()` 一致"的检查。

## 4. 消息字段（`src/eso_interfaces/msg/PregmeStatus.msg` 追加）

```text
# ESO 位置通道（NED）
float32[3] position_eso_h_v_ned_m_s
float32[3] position_eso_innovation_ned_m_s
float32[3] position_eso_disturbance_hat_ned_m_s2
uint8      position_eso_status          # pregme::EsoStatus 整数值
uint64     position_eso_timestamp_sample
float64    position_eso_dt_s
# ESO 姿态通道（FRD）
float32[3] attitude_eso_h_omega_frd_rad_s
float32[3] attitude_eso_innovation_frd_rad_s
float32[3] attitude_eso_disturbance_hat_frd_rad_s2
uint8      attitude_eso_status
uint64     attitude_eso_timestamp_sample
float64    attitude_eso_dt_s
# 计数
uint32     eso_update_count
uint32     eso_fault_count
```

约束：

- **只追加，不改已有字段名/位定义**（`FAULT_*`、`VALID_*` 常量一位都不能动，`config_contract.py` 会校验）；
- 字段单位后缀必须与现有风格一致（`_ned_m_s`、`_frd_rad_s` 等）；
- `eso_fault_count` 统计 `NonFiniteInput`/`TimestampRegression`/`DtOutOfRange`/`NeedsReset` 次数，
  `Duplicate` 不计数；
- 消息注释里写清楚"物理量纲依赖 placeholder 换算"。

## 5. 代码结构

新增：

| 文件 | 职责 |
|---|---|
| `src/pregme_control/include/pregme_control/known_input.hpp` | 归一化→物理换算（纯函数、无 ROS 依赖），`KnownInputParams` + `is_valid()` |
| `src/pregme_control/src/known_input.cpp` | 实现：`thrust_to_newtons`、`torque_to_newton_metres`、`body_acceleration_u_v`、`angular_acceleration_u_omega` |
| `src/pregme_control/include/pregme_control/eso_shadow.hpp` | 两路 `pregme::VariableGainEso` + 配置 + 最近估计快照 + 计数；**不含 ROS 类型** |
| `src/pregme_control/src/eso_shadow.cpp` | 卡片逻辑：初始化/重置/更新/失效转移 |
| `src/pregme_control/test/test_known_input.cpp` | 换算单测 |
| `src/pregme_control/test/test_eso_shadow.cpp` | 编排单测（不启 ROS 运行时，直接喂 `Vector3d` + 时间戳） |
| `src/pregme_control/test/test_shadow_no_output.py` | launch_testing：影子模式下 `/fmu/in/*` 零消息 |
| `config/shadow_default.yaml` | 影子参数集 |
| `tools/shadow_budget.py` | CPU / 抖动 / 带宽测量脚本 |
| `docs/m4_shadow_report.md` | 报告 |

修改：

| 文件 | 改动 |
|---|---|
| `runtime_config.hpp/.cpp` | 新增字段、参数声明、校验 |
| `pregme_control_node.cpp` | 构造 `EsoShadow`；回调里驱动；50 Hz 定时器填状态；`publish_control` 守卫 |
| `eso_interfaces/msg/PregmeStatus.msg` | 第 4 节字段 |
| `config/parameter_schema.yaml`、`docs/parameter_dictionary.md`、`docs/test_matrix.md` | 同步 |
| `src/pregme_control/test/config_contract.py` | schema/声明一致性、影子参数文件契约 |

## 6. 行为规格

### 6.1 影子管线

```
local_position 回调 (≈100 Hz)
  ├─ 校验 finite / 有效标志（沿用现有输入校验）
  ├─ u_v = g*n - R*(T_vec/m)          ← 用最新 attitude 与 native thrust 镜像
  └─ position_eso.update(v_ned, u_v, timestamp_sample)

angular_velocity 回调 (≈200 Hz)
  ├─ u_omega = I^-1(tau - omega x I omega)
  └─ attitude_eso.update(omega_frd, u_omega, timestamp_sample)

50 Hz 定时器
  └─ 把两路快照 + dt + 计数写进 PregmeStatus 并发布
```

- 位置 ESO 的 `y` 用 `vehicle_local_position.vx/vy/vz`，**不要**用位置差分；
- 姿态 ESO 的 `y` 用 `vehicle_angular_velocity.xyz`（FRD，rad/s）；
- `u_v` 里的 `R` 用最近一次 `vehicle_attitude`（四元数→旋转矩阵，NED←FRD）；
- `T_vec` 用最近一次 `vehicle_thrust_setpoint`（FRD）经 `known_input` 换算；
- 任一依赖输入过期（沿用 `state_timeout_ms`）→ 该路 ESO `reset()` 并置对应 fault，**不要**喂旧值；
- 模式从 0 切到 1 或反向时，**两路 ESO 都 reset**（时间基准可能不连续），并记录一次事件；
- `algorithm_ready()` 仍保持 `false`，但**不要**因为它是 false 就跳过 ESO 计算——影子必须真算。

### 6.2 影子不写输出的三重保证

1. `publish_control()` 第一行守卫：`if (mode < Mode::BoundedCompensation || !enable_control_output) return;`
   —— 覆盖 `OffboardControlMode`、推力、力矩三个话题；
2. 模式 1 下 `enable_control_output` 视为无效，即使被设为 true；
3. launch test 实测：模式 0 与模式 1 各跑 10 s，订阅 `/fmu/in/vehicle_thrust_setpoint`、
   `/fmu/in/vehicle_torque_setpoint`、`/fmu/in/offboard_control_mode`，
   **断言收到 0 条消息**。注意：节点构造时就 `create_publisher`，所以不能用
   `ros2 topic info` 的发布者数量作为证据，必须用消息计数。

## 7. 测试规格

| 编号 | 文件 | 用例 |
|---|---|---|
| M4-KI-01 | test_known_input.cpp | 悬停归一化 0.5 + 质量 7.72 kg → `T = 75.72 N`（±1e-9） |
| M4-KI-02 | 同上 | 零油门 → 0 N；负轴 → 负推力；非法参数（0 质量、0 悬停值）→ `is_valid()==false` |
| M4-KI-03 | 同上 | `u_v = g*n - R*T/m` 在三组姿态下与手算一致 |
| M4-KI-04 | 同上 | `u_omega` 对单位阵惯量、零角速度、零力矩 → 0；对已知 tau 与解析解一致 |
| M4-ES-01 | test_eso_shadow.cpp | 首样本 `initialized`；第二样本 `integrated`；快照字段与直接调用内核一致 |
| M4-ES-02 | 同上 | 输入非有限 / 时间戳倒退 → fault 计数 +1、`needs_reset`，`reset()` 后恢复 |
| M4-ES-03 | 同上 | 过期输入不喂旧值：超时后强制 reset |
| M4-NO-01 | test_shadow_no_output.py | 模式 0、模式 1 各 10 s，`/fmu/in/*` 消息数 == 0 |
| M4-NO-02 | 同上 | 模式 1 下 `enable_control_output=true` 仍为 0 条 |
| M4-ST-01 | test_node_safety.py 扩展 | 状态消息里 ESO 字段有限、`eso_update_count` 随样本增长 |

## 8. 预算与验收

| 指标 | 门槛 | 测法 |
|---|---|---|
| 影子等价 | `/fmu/in/*` 消息数 **0**（两模式） | M4-NO-01/02 |
| ESO 单次耗时 | < 50 µs | M3 已测 0.276 µs，这里只做回归 |
| 状态发布抖动 | p99 < 2 ms @ 50 Hz | `tools/shadow_budget.py` 记录时间戳差分 |
| 节点 CPU | < 20% 单核 | `pidstat -p <pid> 1`，取 60 s 均值 |
| 状态带宽 | < 50 KB/s | 消息大小 × 50 Hz |
| rosbag 码率 | < 1 MB/s | 只录 `/eso/pregme/*` 与 8 个输入 |

预算数值写进 `docs/test_matrix.md` 的 M4 行，实测值写进 `docs/m4_shadow_report.md`。

## 9. 文档与提交

- `docs/parameter_dictionary.md`：新增 8 个参数（单位、范围、默认、失效行为、来源=paper/fixture/shadow）；
- `docs/uorb_contract.md`：状态主题新增字段与单位；
- `docs/test_matrix.md`：M4 行（编号见第 7 节）；
- `docs/m4_shadow_report.md`：实现范围、换算假设、实测预算、未覆盖项（SITL 留给 M8）；
- 提交拆分：
  - `04a px4-msg: add ESO fields to PregmeStatus`
  - `04b px4-params: add shadow parameter set and runtime validation`
  - `04c px4-shadow: run position and attitude ESO without control output`
  - `04d test: prove shadow mode writes no PX4 command`
  - 每个提交正文写：公式编号、影响文件、无飞行输出变更、测试命令与结果、回滚方式。

## 10. 禁止事项

- **不改** `config/m2_fixture.yaml`、`m2_fixture_metadata.yaml`、`test/pregme/data/*`、`tools/pregme_reference/*`；
- **不改** `PregmeStatus.msg` 已有字段与 `FAULT_*`/`VALID_*` 位定义；
- **不改** `pregme_core` 的数学实现（M3 已验收，改它要重跑黄金测试）；
- 不在影子里写任何 `/fmu/in/*`，包括 `OffboardControlMode`；
- 不用墙钟替代 PX4 时间戳；不用固定 dt 常量；
- 不在节点里做动态内存分配（`subscriber`/`publisher` 构造期除外）；
- 不关闭或跳过现有 44 个测试；不放宽既有断言；
- 不把 `algorithm_ready()` 改成 true（留给 T10/M5 之后评估）。

## 11. 交付方式

1. 先贴第 1 节自检输出；
2. 再给**文件清单 + 每个文件完整内容**（不接受只给 diff 片段）；
3. 再给测试与预算输出（`colcon test-result --all --verbose`、`pytest`、`shadow_budget.py`）；
4. 最后给 4 条 commit 信息与 `git status`；
5. 任何与本文冲突（字段名、参数名、路径、单位）→ 停下报告，不要静默选择。
