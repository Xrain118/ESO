# M3 / T08 Codex 实施任务书：pregme_core 变增益 ESO 数学核心

> 交给 Codex 的方式：在仓库根目录 `/home/ubuntu/ESO-simple-quadcopter` 启动 Codex，首条指令写
> 「严格按 `docs/m3_t08_codex_task.md` 实施，先执行第 0 步清理，然后按交付物清单逐项完成并自测」。
> 本文件是任务的唯一权威规格；与仓库现有代码冲突时，以本文件为准并先报告冲突。

---

## 0. 开工前：清理未提交的半成品

仓库 `1bb7392` 之后存在一批**未提交、未完成、未测试**的 M3 草稿（上一轮试探性写入，不可复用）。
先删除，保证从冻结基线开始：

```bash
cd /home/ubuntu/ESO-simple-quadcopter
rm -rf src/pregme_core/include/pregme_core/eso.hpp \
       src/pregme_core/include/pregme_core/envelope.hpp \
       src/pregme_core/include/pregme_core/preset_trajectory.hpp \
       src/pregme_core/include/pregme_core/variable_gain.hpp \
       src/pregme_core/src/eso.cpp \
       src/pregme_core/test/data \
       tools/pregme_reference/generate_cpp_fixtures.py
git status --porcelain=v1   # 期望只剩两份计划文档：m2_pr2_position_eso_plan.md、m3_t08_codex_task.md
```

**不要**删除或修改 `test/pregme/data/*`、`config/*.yaml`、`tools/pregme_reference/*.py`（除新增生成器外）。

---

## 1. 项目背景（读到这一节就足够开工）

- 仓库：ROS 2 Humble 工作区，`src/` 下有 `pregme_core`、`pregme_control`、`eso_interfaces`、`eso_bringup`。
- 论文：`arXiv:2512.22957v1`（PreGME，变增益 ESO + 预设性能控制），公式已冻结在
  `docs/formula_traceability.md`，参数冻结在 `config/paper_default.yaml`。
- 阶段：M0 基线、M1 公式与接口冻结、**M2 已完成**（双精度 Python 参考实现 + 黄金数据，
  提交 `1bb7392`）。现状：`pregme::algorithm_ready()` 仍返回 `false`，任何飞行输出路径未启用。
- 本任务 = **M3 / T08**：把论文式 (3)(4) 的变增益 ESO 从 Python 参考实现搬进
  **C++17、无 ROS 依赖、无堆分配** 的 `pregme_core`，并用 M2 黄金数据逐样本对齐。
- 生产代码唯一来源是 C++；Python 只做参考与黄金数据来源，**不得**在 C++ 里调用 Python，
  也**不得**把 Python 算法改写成"另一套近似"。

## 2. 必须当作输入的冻结事实

### 2.1 公式

```
式(3)  h_dot = alpha * g(e) / epsilon + u,   e = y1 - h,   Delta_hat = alpha * g(e) / epsilon
式(4)  g(e)   = [(exp(e) + exp(-e)) / (w * (exp(e) + exp(-e)) + d)] * e
式(7)  位置通道：y1 = v (NED, m/s), u = u_v (NED, m/s^2), Delta_hat = Delta_v_hat (m/s^2)
式(14) 姿态通道：y1 = omega (FRD, rad/s), u = u_omega (FRD, rad/s^2), Delta_hat = Delta_omega_hat
```

式 (4) 必须用**等价稳定形式**实现（禁止直接算 `exp(+e)`）：

```
sech(e) = 2*exp(-|e|) / (1 + exp(-2|e|))
g(e)    = e / (w + 0.5*d*sech(e))
```

小误差斜率 = `1/(w + d/2)`；A-01 约定：带单位误差直接代入 SI 数值，不加归一化尺度。

### 2.2 离散语义（与 M2 Python 参考逐条一致，不得自行发挥）

1. 区间 `[t_k-1, t_k]` 用 `t_k-1` 时刻的 `y`、`u` 做**零阶保持**，四阶 Runge-Kutta 推进 `h`。
2. 到达 `t_k` 后，用**更新后的 h** 与**当前 y** 解析计算 innovation 和 `Delta_hat`（禁止用状态差分反推）。
3. 首个有效样本按 `h(0) = y(0)` 初始化，innovation 与 `Delta_hat` 置零，**不推进积分器**。
4. 相等时间戳 = 良性重复：不消耗载荷、不推进积分器、返回缓存估计，`valid=true, integrated=false`。
5. 时间戳为 0、时间戳倒退、dt 越界、输入非有限 → **锁存失效**（`needs_reset=true`，清空缓存），
   之后每次调用都返回 `NeedsReset`，必须显式 `reset()` 才能重新初始化。
6. `dt` 只能来自 PX4 采样时间戳之差；不得用墙钟、不得用固定 dt 常量。

RK4 的运算顺序必须与参考实现一致（保证逐位可比）：

```
k1 = f(h)
k2 = f(h + 0.5*dt*k1)
k3 = f(h + 0.5*dt*k2)
k4 = f(h + dt*k3)
h_next = h + dt*(k1 + 2*k2 + 2*k3 + k4)/6
f(s)   = alpha * g(y - s) / epsilon + u        # 先乘 alpha，再除 epsilon，最后加 u
```

### 2.3 参数（读这些值，禁止另设默认值）

| 量 | 位置通道 | 姿态通道 | 来源 |
|---|---|---|---|
| `alpha` (s^-1) | `[0.1, 0.1, 0.1]` | `[1.0, 1.0, 1.0]` | `config/paper_default.yaml` |
| `epsilon` | `[0.5, 0.5, 0.5]` | `[0.25, 0.25, 0.25]` | 同上，要求 `0<eps<1` |
| `w`, `d` | `0.5`, `5.0` | 同左 | 同上 |
| dt 窗口 | `[0.005, 0.02]` s（含端点） | 同左 | `config/m2_fixture.yaml` |

黄金数据采样周期 `dt = 0.01 s`，时间戳单位微秒，从 1 s 起（`1000000 us`）每 10 ms 一个样本。

### 2.4 黄金数据（只读，禁止修改或重新生成）

| 数据集 | 文件 | 样本数 | 状态列 | SHA-256 |
|---|---|---|---|---|
| 位置 ESO `position_eso_v1` | `test/pregme/data/position_eso_v1.csv` | 1201 | `status`,`integrated` | `04de6cc179b16698d32ef10338aff0855afbb903a482e648b2aa8c7e51916d14` |
| 姿态 ESO `attitude_eso_v1` | `test/pregme/data/attitude_eso_v1.csv` | 1201 | `status`,`integrated` | `2b1bd64596c8e73488502b89ca32485a1daa20ba088992119fb5fd7f2099e9ac` |

`config/paper_default.yaml` 的 SHA-256 必须是
`6f7559bad4f0f3e28a81b2cbfa0d552bc51c8b024d6b509a1bb0bd7780b2bf8b`（生成器里留作常量）。

列名（生成器解析用）：

- 位置：`velocity_ned_m_s_{x,y,z}`、`known_acceleration_ned_m_s2_{x,y,z}`、
  `h_v_ned_m_s_{x,y,z}`、`innovation_ned_m_s_{x,y,z}`、`disturbance_hat_ned_m_s2_{x,y,z}`
- 姿态：`angular_velocity_frd_rad_s_{x,y,z}`、`known_angular_acceleration_frd_rad_s2_{x,y,z}`、
  `h_omega_frd_rad_s_{x,y,z}`、`innovation_frd_rad_s_{x,y,z}`、`disturbance_hat_frd_rad_s2_{x,y,z}`

状态字符串与枚举值（顺序即契约，**不得改号**）：

```
initialized=0, integrated=1, duplicate=2, invalid_zero_timestamp=3,
timestamp_regression=4, dt_out_of_range=5, nonfinite_input=6, needs_reset=7
```
（C++ 额外允许 `invalid_configuration=8`，它不出现在黄金数据里。）

## 3. 交付物清单

### 3.1 提交 A（必须完成）：ESO 核心

| 路径 | 内容 |
|---|---|
| `src/pregme_core/include/pregme_core/variable_gain.hpp` | `sech_from_negative_exp`、`variable_gain`、`variable_gain_small_error_slope`，全部 `inline`/`noexcept`/`[[nodiscard]]` |
| `src/pregme_core/include/pregme_core/eso.hpp` | `EsoStatus`、`to_string`、`EsoConfig`、`is_valid`、`EsoEstimate`、`EsoUpdate`、两个纯函数内核声明、`VariableGainEso` 类声明 |
| `src/pregme_core/src/eso.cpp` | 上述实现（状态机 + RK4 + 估计） |
| `tools/pregme_reference/generate_cpp_fixtures.py` | 黄金 CSV → C++ `inline constexpr` 头（见 3.3） |
| `src/pregme_core/test/data/position_eso_golden.hpp`（生成） | 1201 个样本 + 参数 + 哈希 + 水印 |
| `src/pregme_core/test/data/attitude_eso_golden.hpp`（生成） | 同上（姿态参数） |
| `src/pregme_core/test/test_variable_gain.cpp` | 见 4.1 |
| `src/pregme_core/test/test_eso_golden.cpp` | 见 4.2 |
| `src/pregme_core/test/test_eso_boundaries.cpp` | 见 4.3 |
| `src/pregme_core/CMakeLists.txt` | 加源文件与 4 个 gtest 目标、测试数据 include 路径 |

### 3.2 提交 B（紧随其后，单独 commit）：包络与预设误差轨迹

| 路径 | 内容 |
|---|---|
| `include/pregme_core/envelope.hpp` | `EnvelopeParameters`、`is_valid`、`envelope`、`envelope_dot` |
| `include/pregme_core/preset_trajectory.hpp` | `PresetTrajectoryParameters`、`is_valid`、`preset_trajectory_b`、`preset_trajectory`、`_dot`、`_ddot` |
| `test/test_envelope.cpp` | 见 4.4 |

公式：

```
rho_i(t)      = (rho_0,i - rho_inf,i) exp(-l_i t) + rho_inf,i
rho_dot_i(t)  = -l_i (rho_0,i - rho_inf,i) exp(-l_i t)
beta_i(t)     = beta_0,i exp(-l_i t) + (b_i/c_i)(1 - exp(-c_i t)) exp(-l_i t)
b_i           = l_i beta_0,i + beta_dot_0,i
```
要求：解析导数、`1-exp(-c t)` 用 `-std::expm1(-c*t)`；`0 < c < 1e-6` 走 `c→0` 极限
（`beta=(b0+b t)e^{-lt}`，`beta_dot=(b-l(b0+bt))e^{-lt}`，`beta_ddot=(l^2(b0+bt)-2lb)e^{-lt}`）；
`c<=0` 判为非法参数。位置通道单位 m，姿态通道无量纲，`l`、`c` 为 s^-1。

### 3.3 生成器要求（`generate_cpp_fixtures.py`）

- CLI：`python3 -m tools.pregme_reference.generate_cpp_fixtures [--data-dir ...] [--output-dir ...]`，默认读写上述路径。
- 参数**不得硬编码**：`alpha/epsilon/w/d` 从 `tools.pregme_reference.equations.load_paper_default()` 取，
  周期窗口从 `test/pregme/data/*_manifest.json` 或现有 fixture loader 取。
- 生成前校验：CSV 的 SHA-256 必须等于清单里的 `csv_sha256`，否则报错退出（防止被改过的黄金数据出题）。
- 输出头文件必须带：论文参数哈希、CSV 哈希、fixture 水印 `FIXTURE:m2_fixture_v1:072d67e9ccfb`、公式编号。
- 数值用 `repr(float)` 输出（17 位有效数字可精确回读）。
- 重复运行输出**逐字节一致**（无时间戳、无随机顺序）。
- 生成结构（与 C++ 测试配套）：

```cpp
struct EsoGoldenSample {
  std::uint64_t timestamp_us;
  double y[3];
  double u[3];
  double h[3];
  double innovation[3];
  double disturbance_hat[3];
  std::uint8_t status;   // pregme::EsoStatus 的整数值
  bool integrated;
};
inline constexpr EsoGoldenSample kPositionEsoSamples[] = { ... };
inline constexpr std::size_t kPositionEsoSampleCount = ...;
inline constexpr double kPositionEsoAlpha[3] = { ... };
// 同理 kAttitudeEso*
```

### 3.4 文档（提交 A 内）

- `docs/formula_traceability.md`：新增「M3 C++ 实现映射」小节（公式编号 ↔ C++ 符号 ↔ 黄金数据 ↔ 容差），
  并登记 `invalid_configuration` 这一 C++ 独有状态。
- `docs/test_matrix.md`：新增 M3 测试行（编号建议 `M3-ESO-01..`、`M3-GOLD-01..`）。
- `docs/m3_core_report.md`（新建）：实现范围、离散语义、容差、实测最大偏差、性能测量、未覆盖项。

## 4. 测试规格（全部为 gtest，风格参照 `test/test_safety_gate.cpp`）

### 4.1 `test_variable_gain.cpp`

| 用例 | 期望 |
|---|---|
| `g(0)` | 恰为 0 |
| 小误差斜率 | `g(1e-8)/1e-8 ≈ 1/(w+d/2)`，相对误差 `<1e-9` |
| 奇函数 | `g(-e) == -g(e)`，5 个 e 值精确或 `<1e-15` |
| 大误差稳定 | `e=±1e300`：结果有限、无 `inf/nan`、符号正确 |
| 单调 | `x>0` 时 `g` 严格递增（取 20 个点） |
| `d=0` | `g(e)=e/w` 退化正确，不除零 |

### 4.2 `test_eso_golden.cpp`（核心验收）

对位置、姿态各跑一遍：

1. 用黄金头里的参数构造 `EsoConfig`（`alpha/epsilon/w/d/min/max`），构造 `VariableGainEso`。
2. 逐样本调用 `update(y, u, timestamp_us)`，比对：
   - `status` 字符串（`pregme::to_string` vs 黄金 `status` 整数 → 反查字符串）；
   - `integrated` 标志；
   - `h[3]`、`innovation[3]`、`disturbance_hat[3]`。
3. 容差：`|a-e| <= 1e-12 + 1e-12*|e|`（双精度同算法，实测应 ≤1e-13）。
   失败时用 `SCOPED_TRACE` 打印**样本索引、字段名、轴、期望值、实际值、偏差**。
4. 测试结束打印/断言最大绝对偏差（写进 `docs/m3_core_report.md`）。
5. 额外断言：首样本 `status==initialized` 且 `h==y`、innovation/dhat 全零；第 2 个样本起为
   `integrated`；`kPositionEsoSampleCount == 1201` 且与 CSV 行数一致。
6. **禁止**为了通过而跳过任何样本、降采样或放宽容差。

### 4.3 `test_eso_boundaries.cpp`

| 输入 | 期望 status | 其它期望 |
|---|---|---|
| `timestamp_us=0` | `invalid_zero_timestamp` | `valid=false`，锁存 |
| 时间戳倒退 | `timestamp_regression` | 锁存 |
| 时间戳相等（第 2 次） | `duplicate` | 返回缓存，`valid=true`，`integrated=false` |
| dt=0.004 s（<min） | `dt_out_of_range` | 锁存 |
| dt=0.021 s（>max） | `dt_out_of_range` | 锁存 |
| dt=0.005 s / 0.020 s（端点） | `integrated` | 端点合法 |
| `y` 含 NaN | `nonfinite_input` | 锁存，缓存清空 |
| `u` 含 +inf | `nonfinite_input` | 锁存 |
| 锁存后再 update | `needs_reset` | 不自动恢复 |
| `reset()` 后首个有效样本 | `initialized` | `h==y` |
| `epsilon=1.0` / `epsilon=0` / `alpha=0` / `w=0` / `max<=min` | `invalid_configuration` | 永不积分 |

### 4.4 `test_envelope.cpp`

- `envelope(0)=rho_0`；`envelope(1e6)≈rho_inf`（`<1e-12` 相对）；
- `envelope_dot(0) = -l*(rho_0-rho_inf)`；
- 五点差分校验 `envelope_dot`、`preset_trajectory_dot`、`preset_trajectory_ddot`（`rtol<=1e-6`，避开 t=0）；
- `beta(0)=beta_0`、`beta_dot(0)=beta_dot_0`（`<=1e-12`）；
- 小 c 分支：`c=1e-9` 与极限式在 `t=0.1,1,5` 的相对误差 `<1e-8`；
- `is_valid` 拒绝：`rho_0<=rho_inf`、`rho_inf<=0`、`l<=0`、`c<=0`、NaN。

## 5. 设计约束（硬性）

- C++17；库本体**不得**依赖 ROS、Eigen、gtest、STL 容器；只用 `std::array`、`<cmath>`、`<cstdint>`。
- 禁止：`new`/`delete`/`malloc`、`std::vector`/`std::string`、异常、RTTI、I/O、可变静态变量、
  递归、无界循环、`assert` 作为控制流。
- 双精度；`float` 只出现在 ROS 边界（本任务不涉及）。
- 位置与姿态**共用同一个类/内核**，不得复制第二套数学；通道差异只允许在配置和字段命名上。
- 所有对外函数 `noexcept`；参数非法用返回值表达，不抛异常。
- 编译必须 `-Wall -Wextra -Wpedantic` **零告警**（`CMakeLists.txt` 已有该配置，新目标照抄）。
- 注释用中文，保留"论文式 (3)/(4)"这类编号锚点。
- `pregme::algorithm_ready()` **保持 `false`**（由 T09 影子模式接入后才可评估）。

## 6. 构建与自测命令（必须全部跑过并把输出贴进交付说明）

```bash
cd /home/ubuntu/ESO-simple-quadcopter
source /opt/ros/humble/setup.bash
colcon build --packages-select pregme_core --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --packages-select pregme_core
colcon test-result --verbose

# Python 参考回归（证明没动坏 M2）
export PYTHONNOUSERSITE=1
source /home/ubuntu/.venvs/eso-simple-quadcopter-m2/bin/activate
python3 -m pytest test/pregme -q          # 期望 124 passed

# 证明黄金数据未被篡改
git status --porcelain=v1                 # 不得出现 test/pregme/data 下任何条目
sha256sum test/pregme/data/position_eso_v1.csv      # 04de6cc...
sha256sum test/pregme/data/attitude_eso_v1.csv      # 2b1bd64...
```

## 7. 性能与安全测量（写入 `docs/m3_core_report.md`）

- `test_eso_performance`（可并入 boundaries）：Release 下连续 200000 次 `update`，用
  `std::chrono::steady_clock` 统计平均与最坏耗时；断言平均 `< 5 us/次`（宽松），打印实测值。
- `static_assert(sizeof(VariableGainEso) <= 256)`；`sizeof(EsoEstimate)` 记录。
- 记录 `y=±1e300` 时结果仍有限（无 `inf`/`nan`）。

## 8. 验收定义（DoD）

- [ ] 提交 A：ESO 核心 + 生成器 + 两路黄金向量测试全部通过；
- [ ] 提交 B：包络与预设误差轨迹 + 测试通过；
- [ ] 编译零告警；`colcon test-result --verbose` 全绿；
- [ ] 两路黄金逐样本比对，最大偏差记录在案（预期 ≤1e-13，若 >1e-12 必须解释而不是放宽容差）；
- [ ] 边界表 12 个用例逐条覆盖；
- [ ] Python 回归仍为 `124 passed`；黄金 CSV 哈希不变；
- [ ] `algorithm_ready()` 仍为 `false`；`pregme_control`、PX4、ROS 消息均未改动；
- [ ] 文档两处更新 + `docs/m3_core_report.md` 落地；
- [ ] 提交信息：
  - `03a px4-lib: add variable-gain ESO math core`
  - `03b px4-lib: add performance envelope and preset trajectory`
  - 正文各写：公式编号、影响文件、无飞行输出变更、测试命令与结果、回滚方式（revert 本提交）。

## 9. 明确不做（防止范围蔓延）

- 不实现位置/姿态**控制律**（式 (8)(9)(15)–(21)）——留给后续 PR。
- 不改 `pregme_control` 节点、不改 `eso_interfaces`、不改 PX4、不加 ROS topic。
- 不改 `tools/pregme_reference/*` 已有实现（除新增生成器）、不改任何 CSV/YAML。
- 不做单精度版本、不做 SIMD、不做定点化。
- 不写占位实现、不返回常量、不 `TODO` 后置。
- 不通过 `#ifdef` 关闭测试或降低断言强度。

## 10. 交付方式

1. 按第 0 步清理，`git status` 贴给我确认。
2. 先给**文件清单 + 每个文件的完整代码**，不要只给 diff 片段（我要能整文件替换）。
3. 再给命令执行结果（build/test/pytest/哈希）。
4. 最后给两条 commit 的完整信息。
5. 遇到本任务书与仓库实际不一致（列名、路径、API），**停下来报告**，不要静默选择。
