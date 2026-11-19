# M2 PR2 位置 ESO 参考实现 · 代码编写计划

> 交付对象：编码代理（Codex）
> 基线提交：`fdc34c3e557233bde199d1af23e7ac857701a1a9`（分支 `codex/simple-quadcopter`）
> 里程碑：M2 论文公式级参考实现 · PR2
> 门禁：G1（公式追踪、参考曲线、黄金数据 → 才可进入 M3 ESO C++ 核心）
> 本文件是执行规格，不是建议。凡标注「必须」的条目即为验收条件。

---

## 0. 一句话任务

在 `tools/pregme_reference/` 中实现论文式 (3) 变增益 ESO 与式 (7) 位置 ESO 的**唯一一份**双精度参考实现，附单元测试与黄金向量，并更新三处文档；**不得改动任何生产代码路径**。

---

## 1. 开工前必读（按顺序，只读，不要修改）

| 文件 | 读什么 |
|---|---|
| `docs/formula_traceability.md` | 公式编号与接口映射、`§离散与导数接口`（时间语义权威来源）、勘误表、A-01/A-03 假设 |
| `config/paper_default.yaml` | 第 92-100 行：式 (7) 的参数与公式注释；第 26-35 行：符号速查 |
| `docs/m2_reproduction_report.md` | PR1 的写法范式：假设编号、容差表、勘误、重跑方法 |
| `tools/pregme_reference/equations.py` | 第 345-379 行：`variable_gain()` 与**预留的扩展位置**（你要填的就是这里指向的内容） |
| `tools/pregme_reference/envelope.py` | 代码风格范式：`_axis_vector` / `_finish` / 中文 docstring / 带字段名的 `ValueError` |
| `test/pregme/test_equations.py` | 测试风格范式：用例命名 `test_m2_xxx_NN_...`、`pytest.approx`、`pytest.raises(match=字段名)` |
| `test/pregme/conftest.py` | 导入机制：`sys.path` 注入仓库根，测试内用 `from tools.pregme_reference...` |
| `src/pregme_core/include/pregme_core/timestamp_tracker.hpp` | 时间戳语义的 C++ 侧对照（只读，理解语义，不修改） |

---

## 2. 硬约束（违反即视为未完成）

1. **不得修改** `config/paper_default.yaml`。当前 SHA-256 为
   `6f7559bad4f0f3e28a81b2cbfa0d552bc51c8b024d6b509a1bb0bd7780b2bf8b`，
   是 `docs/m2_reproduction_report.md` 的可追溯锚点，改一个字节即失效。
   需要新参数走 `config/m2_fixture.yaml`（当前 SHA-256 `d776911e54a1f35c2c61e876298bfb9ce9de9735159efd05a93998e7de1769fe`）。
2. **不得修改** `src/` 下任何文件。`pregme::algorithm_ready()` 必须保持 `false`；C++ 核心是 M3 的工作。
3. **不得修改**已有 46 个 pytest 用例。若确有必要，必须在完成回报中逐条列出改动与理由。
4. **不得实现**式 (8)、(9)、(14)、(15)、(16)、(17)-(21)。式 (8)(9) 是 T05，式 (14) 是 T04，姿态通道一律不碰。
5. **不得新增第三方依赖**。只用 `numpy`、`pytest`、`dataclasses`、`typing`，Python 目标版本 3.10。
6. **不得重写 `g(e)`**。必须复用 `equations.variable_gain()`，禁止在 `eso.py` 里复制一份。
7. **不得使用墙钟时间**。`dt` 只能由传入的样本时间戳之差产生；模块内禁止 `time.time()` / `datetime.now()` / `monotonic()`。
8. **不得提交** `__pycache__/`、`.pytest_cache/`、`build/`、`install/`、`log/`（已在 `.gitignore`，但不要 `git add -f`）。

---

## 3. 冻结公式（照抄，不要自行推导或"改进"）

### 3.1 式 (4) 变增益（已实现，直接调用）

```text
g(e) = e / (w + (d/2)·sech(e)),    sech(e) = 2·exp(-|e|)/(1 + exp(-2|e|))
```

小量斜率 `1/(w + d/2)`；大误差 `g(e) → e/w`。实现见 `equations.variable_gain`。

### 3.2 式 (6) 位置紧凑动力学

```text
v̇ = u_v + Δ_v
u_v = g_n·n − T_vec/(m_B + m_R)          n = [0,0,1]ᵀ（NED）
```

参考实现**只接收 `u_v` 作为输入数组**，不构造 `T_vec`（那需要 PX4 原生推力，属 T05/T09）。

### 3.3 式 (3) 变增益 ESO（通用标量形式）

```text
ḣ = α·g(e)/ε + u
e = y − h
Δ̂ = α·g(e)/ε
```

约束：`α > 0`，`ε ∈ (0,1)`，`h(0) = y(0)`。

### 3.4 式 (7) 位置 ESO（三条 NED 通道的实例化）

```text
ḣ_v,i = α_v,i·g(e_v,i)/ε_v,i + u_v,i
e_v,i = v_i − h_v,i
Δ̂_v,i = α_v,i·g(e_v,i)/ε_v,i
初值 h_v(0) = v(0)
```

符号：`v` 为 NED 线速度 [m/s]，`h_v` 为观测器速度状态 [m/s]，`u_v` 为已知输入 [m/s²]，`Δ̂_v` 为机械臂耦合扰动估计 [m/s²]。

### 3.5 论文参数（只从 YAML 读取，禁止硬编码）

| 参数 | 值 | 来源键 |
|---|---|---|
| `w` | `0.5` | `variable_gain.w` |
| `d` | `5.0` | `variable_gain.d` |
| `α_v` | `[0.1, 0.1, 0.1]` | `position.eso.alpha_s_inv` |
| `ε_v` | `[0.5, 0.5, 0.5]` | `position.eso.epsilon` |
| `m_B + m_R` | `5.40 + 2.32 = 7.72` | `nominal_platform.*`（本 PR 不消费，留给 T05） |
| `period` 上下界 | `0.005 / 0.02` s | `fixture.minimum_period_s` / `maximum_period_s`（构造参数传入，不写死） |

---

## 4. ⚠️ 关键语义消解：`Δ̂` 在哪个状态上求值

这是本 PR 唯一有歧义的地方，**按此实现，不要自选**：

> `Δ̂` 在**更新后的状态 `h_next`** 上求值，即 `Δ̂ = α·g(y − h_next)/ε`。

理由：式 (3) 把 `ḣ` 与 `Δ̂` 列为同一组输出，二者是同一状态下的同一表达式的两个侧面；若用 `(h_next − h_prev)/dt − u` 反推，就变成数值微分，与 `§离散与导数接口`「用解析式，不做数值微分」冲突。

**推论（测试要据此写）**：`Δ̂` 与 `(h_next − h_prev)/dt − u` **不相等**，差值随 `dt` 收敛到 0。任何把二者写成等式的测试都是错的。

---

## 5. 离散语义（逐条实现，这是 M1 冻结契约）

设 `dt_us = t_us − prev_t_us`，`dt = dt_us / 1e6`。

| 输入情况 | `h` 变化 | `valid` | `reason` | 内部状态 |
|---|---|---|---|---|
| 首个有效样本 | `h ← y`（**不推进积分**） | `true` | `""` | `initialized = true`，`prev_t_us = t_us` |
| `dt_us == 0`（重复样本） | 不变 | `true` | `""` | 保持（`prev_t_us` 不更新也等价） |
| `dt < min_period` 或 `dt > max_period` | 不变 | `false` | `"period_out_of_range"` | `initialized = false` |
| `dt_us < 0`（时间戳倒退） | 不变 | `false` | `"timestamp_regression"` | `initialized = false` |
| `t_us <= 0`（零/负时间戳） | 不变 | `false` | `"zero_timestamp"` | `initialized = false` |
| 任一输入非有限（NaN/Inf） | 不变 | `false` | `"non_finite_input"` | `initialized = false` |
| 形状非 `(3,)` | 不变 | `false` | `"invalid_shape"` | `initialized = false` |

补充规则：

- **重复样本不是故障**（`valid = true`），只是不推进积分器。这一条直接来自 `formula_traceability.md`：*"相同时间戳为重复样本，不更新积分器；倒退、零值或 dt 越界使内部状态失效并要求重新初始化。"*
- 失效后**必须重新初始化**才能恢复：`initialized = false` 时，下一个有效样本走「首个有效样本」路径（`h ← y`），不允许静默续算。
- 失效时返回**上一有效值**的只读副本，并置 `valid = false`；调用方必须先检查 `valid`。
- 提供公开 `reset()`：清空 `initialized`，等价于「重新初始化」。

### RK4（样本保持）

`v`（测量）与 `u`（输入）在一个步长内保持不变：

```text
k1 = α·g(y − h            )/ε + u
k2 = α·g(y − (h + dt/2·k1))/ε + u
k3 = α·g(y − (h + dt/2·k2))/ε + u
k4 = α·g(y − (h + dt  ·k3))/ε + u
h_next = h + (dt/6)·(k1 + 2·k2 + 2·k3 + k4)
Δ̂      = α·g(y − h_next)/ε
```

必须逐轴独立运算（`α`、`ε`、`y`、`u` 均为 3 维）。**禁止**用 Euler 或 `scipy`。

---

## 6. 交付物

### 6.1 `tools/pregme_reference/eso.py`（新建）

```python
"""论文式 (3) 变增益 ESO 与式 (7) 位置 ESO 的参考实现。"""

# 公共导出
variable_gain_eso_step(h, y, u, alpha, epsilon, w, d, dt) -> tuple[np.ndarray, np.ndarray]
    # 式 (3) 单步 RK4。返回 (h_next, delta_hat)。纯函数，不改入参。

@dataclass(frozen=True)
class EsoOutput:
    h: np.ndarray            # (3,) float64，观测器状态 [m/s]
    delta_hat: np.ndarray    # (3,) float64，扰动估计 [m/s²]
    valid: bool
    reason: str              # 合法时为 ""

class PositionEso:
    def __init__(self, parameters: EsoParameters, gain: VariableGainParameters,
                 minimum_period_s: float, maximum_period_s: float) -> None
    def update(self, velocity_ned, input_ned, timestamp_us: int) -> EsoOutput
    def reset(self) -> None
    @property
    def initialized(self) -> bool
```

要求：

- 复用 `from .equations import EsoParameters, VariableGainParameters, variable_gain`。
- 所有返回数组为 `float64`、形状 `(3,)`、**只读副本**（`setflags(write=False)`，沿用 `equations._vector3` 的做法）。
- 构造参数校验，非法时抛 `ValueError`，消息**必须包含字段名**（`alpha` / `epsilon` / `minimum_period_s` / `maximum_period_s`），与既有风格一致：
  - `alpha` 逐轴 `> 0`；`epsilon` 逐轴位于 `(0,1)`；`0 < minimum_period_s < maximum_period_s`。
- docstring 用中文，标注公式编号、单位、坐标（NED，m/s 与 m/s²），并引用 A-01。
- 文件末尾**不要**再留「未来扩展」注释占位（PR1 那样是为了不写伪实现；本次是真的实现）。

### 6.2 `test/pregme/test_eso.py`（新建）

见第 7 节规格。命名 `test_m2_eso_NN_<snake_case>`，与 `test_matrix.md` 的编号一一对应。

### 6.3 `tools/pregme_reference/generate_golden_vectors.py`（新建）

见第 8 节规格。可用 `python3 -m tools.pregme_reference.generate_golden_vectors` 运行。

### 6.4 `test/pregme/data/position_eso_golden.npz`（新建，产物）

由 6.3 生成并提交。新建目录 `test/pregme/data/`。

---

## 7. 测试规格（M2-ESO-01 ~ 11）

容差一律显式写出，禁止用 `pytest.approx` 的默认相对容差。

| 编号 | 前置 | 动作 | 断言 |
|---|---|---|---|
| **01 初值** | `α=[0.1]*3, ε=[0.5]*3, w=0.5, d=5.0`，`min/max=0.005/0.02` | 首样本 `v=[1,2,3]`, `u=0`, `t=1_000_000` | `h == v` 逐元素**精确**；`delta_hat == 0` 精确；`valid is True`；`initialized is True` |
| **02 `Δ̂` 定义** | 同上 | 连续两步，取第 2 步输出 | 用 `alpha*variable_gain(v - h_next, w, d)/epsilon` **独立重算**，与 `delta_hat` 逐元素 `assert_array_equal`（相对 0、绝对 0）。**不要**再额外断言它与 `(h_next-h_prev)/dt - u` 不等：该差在稳态下退化为 0，会导致不稳定测试；上面的全等断言本身已足以排除「用差分反推」的实现 |
| **03 常值扰动收敛** | 被控对象 `v̇ = u + Δ`，`Δ=[1,1,1]`，`u=0`，`dt=0.01`，**60 s**（见下方时长依据） | 同步积分对象与观测器 | 末端 `abs(Δ̂ − Δ)/Δ < 1e-6`；且观测误差 `e = v − h` 满足 `abs(α·g(e)/ε − Δ) < 1e-9·Δ`（`e` 为稳态值，不是 0 —— 这是 ESO 的正确性判据，不要断言 `e → 0`） |
| **04 阶跃扰动** | `Δ` 在 `t=5 s` 由 `[0.5]*3` 跳到 `[1.5]*3`，`dt=0.01`，15 s | 同 03 | 阶跃后 `Δ̂` **单调**趋近新值；**无过冲**（`Δ̂ ≤ 1.5·(1+1e-12)`）；无振荡（单调性逐样本检查） |
| **05 RK4 阶数** | 直接调用 `variable_gain_eso_step`（**不经** `PositionEso` 的周期上下界校验，否则 `dt/16` 会被判越界），固定 1 s 时长 | 分别用 `dt` 与 `dt/2`，与 `dt/16` 的参考解比较 | `err(dt/2)/err(dt)` ∈ `[1/16·0.5, 1/16·2]`（四阶收敛；Euler 会给出 1/2，测试必须能区分） |
| **06 时间语义** | 逐条覆盖第 5 节表格 | 构造重复、倒退、零、越界、非有限、错误形状 | 每条的 `valid` / `reason` 与表格**完全一致**；失效后下一有效样本使 `h == v`（证明重新初始化）；重复样本后 `h` **不变**且 `valid is True` |
| **07 通道独立** | 三轴取不同 `Δ`、不同 `α`、不同 `ε` | 与三次独立标量运行对比 | `assert_allclose(rtol=1e-15, atol=0)`；证明没有跨轴耦合 |
| **08 大误差有界** | `e = 1e3` 与 `1e6` | 单步 | 结果全部 `isfinite`；`Δ̂ ≈ α·(e/w)/ε`，`rtol=1e-12`（沿用 M2-GAIN-03 结论，不重新引入 `exp(+\|e\|)`） |
| **09 参数校验** | 非法构造参数：`alpha=0`、`epsilon=0`、`epsilon=1`、`min=0`、`min>max` | 构造 | `pytest.raises(ValueError, match=<字段名>)` |
| **10 入参不变性** | 传入可写数组 | 调用 `update` | 入参数组在调用后**逐元素不变**；返回数组 `writeable is False` |
| **11 黄金向量回归** | 加载 `data/position_eso_golden.npz` | 重放 | `h`、`delta_hat` 与存档 `rtol=1e-12, atol=1e-15`；并校验存档元数据里的 `git_head`、`paper_sha256` 与当前仓库一致（不一致则跳过并在 docstring 说明？**不**——直接失败，要求重新生成） |
### 时长与容差的数值依据（改测试前必读）

- M2-ESO-03 用 `Δ=1`、`α/ε=0.2`，稳态解 `e*` 满足 `0.2·g(e*) = 1`，数值约 `e* ≈ 3.4 m/s`。
  该点线性化时间常数约为 `1/(α·g'(e*)/ε) ≈ 2.5 s`，误差按 `exp(-t/2.5)` 衰减。
  要压到相对 `1e-6` 需约 `14` 个时间常数，即 **≥ 35 s**，故取 60 s。
  **不要**把时长改回 20 s 后再放宽容差——那是掩盖收敛不足。
- M2-ESO-04 只断言单调性与无过冲，不断言收敛精度，故 15 s 足够。
- 所有 `pytest.approx` 必须显式给出 `rel` 与 `abs`，禁止用默认容差。

---

## 8. 黄金向量规格

### 8.1 生成器

```bash
cd /home/ubuntu/ESO-simple-quadcopter
export PYTHONNOUSERSITE=1
source /home/ubuntu/.venvs/eso-simple-quadcopter-m2/bin/activate
python3 -m tools.pregme_reference.generate_golden_vectors \
    --output test/pregme/data/position_eso_golden.npz
```

四个工况，`dt = 0.01 s`，`N = 2000`（20 s）：

| 工况键 | 内容 |
|---|---|
| `constant` | `v̇ = u + Δ`，`Δ=[1.0, 1.0, 1.0]`，`u=[0,0,-9.80665]` 的常值输入 |
| `step` | `Δ` 在 `t=5 s` 由 `[0.5]*3` 跳到 `[1.5]*3` |
| `sine` | `Δ_i(t) = 0.5·sin(2π·0.2·t + i·π/3)` 逐轴异相 |
| `noisy` | `constant` 的 `v` 叠加 `σ=1e-3` 白噪声，**固定 `np.random.default_rng(20261118)` 种子** |

### 8.2 存档内容（`npz`，全部 `float64` / `int64`）

```
t_us            (N,)     int64     样本时间戳 [µs]，起点 1_000_000
v_ned           (N,3)   float64    观测输入 [m/s]
u_ned           (N,3)   float64    已知输入 [m/s²]
h_ned           (N,3)   float64    观测器状态
delta_hat_ned   (N,3)   float64    扰动估计
scenario        标量字符串         "constant" | "step" | "sine" | "noisy"
metadata_json   标量字符串         见下
```

`metadata_json` 必须含：

```json
{"schema_version": 1,
 "git_head": "<git rev-parse HEAD 的完整 40 位>",
 "paper_sha256": "<paper_default_sha256() 的返回值>",
 "fixture_watermark": "FIXTURE:m2_fixture_v1:072d67e9ccfb",
 "formula": "(7)",
 "parameters": {"alpha": [...], "epsilon": [...], "w": 0.5, "d": 5.0},
 "dt_s": 0.01, "n_samples": 2000}
```

`fixture_watermark` 必须与 `config/m2_fixture.yaml` 的 `fixture.watermark` **逐字符相同**。

### 8.3 生成器要求

- 只写文件，不改状态；重复运行结果**逐位相同**（`noisy` 用固定种子）。
- 打印生成的路径、`git_head`、样本数。
- 若工作区有未提交改动，**仍然生成**，但在 `metadata_json.git_dirty = true` 记录（用 `git status --porcelain` 是否为空判断）。

---

## 9. 文档改动（三处，不多不少）

### 9.1 `docs/test_matrix.md` 追加

在文件末尾追加一节，表头与现有格式一致：

```markdown
## M2 PR2：位置 ESO

| 编号 | 层级 | 场景 | 通过条件 |
|---|---|---|---|
| M2-ESO-01 | pytest | 初值 | `h(0)=v(0)`、`Δ̂(0)=0`，首样本不推进积分 |
| M2-ESO-02 | pytest | `Δ̂` 定义 | 与 `α·g(y−h_next)/ε` 独立重算逐元素全等（相对 0、绝对 0） |
| M2-ESO-03 | pytest | 常值扰动 | `Δ̂→Δ` 相对误差 `<1e-6`；稳态观测误差满足 `α·g(e)/ε=Δ` |
| M2-ESO-04 | pytest | 阶跃扰动 | 单调趋近、无过冲、无振荡 |
| M2-ESO-05 | pytest | RK4 阶数 | 步长减半误差比为 `1/16`（四阶） |
| M2-ESO-06 | pytest | 时间语义 | 重复/倒退/零/越界/非有限/形状六类各自失效原因正确，重复不失效 |
| M2-ESO-07 | pytest | 通道独立 | 逐轴与独立标量计算一致，`rtol=1e-15` |
| M2-ESO-08 | pytest | 大误差有界 | `\|e\|=1e3/1e6` 时有限且 `g(e)≈e/w` |
| M2-ESO-09 | pytest | 参数校验 | 非法 `α/ε/period` 明确拒绝并报告字段名 |
| M2-ESO-10 | pytest | 入参不变性 | 入参不被改写，返回数组只读 |
| M2-ESO-11 | pytest | 黄金向量 | 与 `data/position_eso_golden.npz` 一致，元数据锚点匹配 |
```

### 9.2 `docs/m2_reproduction_report.md` 追加一节

标题 `## PR2 位置 ESO 参考实现`，必须含：

1. 实现基线：`git rev-parse HEAD` 输出（生成黄金向量时的提交）。
2. 复现目标：式 (6)(7)，位置通道可完整数值复现（引自 `formula_traceability.md` §论文缺参）。
3. **式 (3) 通用化决策**：`variable_gain_eso_step` 为通用标量核，`PositionEso` 为其三通道实例；理由是与式 (14) 形状相同，避免 T04 出现第二份数学。
4. **`Δ̂` 求值位置**：在 `h_next` 上求值，与数值微分反推不相等（引用第 4 节理由）。
5. 容差表（逐条抄第 7 节的断言容差）。
6. 假设：沿用 A-01；新增加一条「A-04：重复时间戳视为良性，不推进积分器，不置故障」。
7. 已知偏差：控制周期仍为夹具占位 `0.01 s`（论文未报告控制器周期），不宣称时序保真度。
8. 重跑方法：与 `§8.1` 相同的 venv 命令 + `python3 -m pytest test/pregme -q`。

### 9.3 `tools/README.md` 追加一行

现有第 3 行后补：

```markdown
`pregme_reference/eso.py` 对应论文式 (3) 变增益 ESO 与式 (7) 位置 ESO；`generate_golden_vectors.py` 生成 M2 黄金向量。
```

---

## 10. 验收（逐条执行，输出必须匹配）

```bash
# 1) 公式参考测试
cd /home/ubuntu/ESO-simple-quadcopter
export PYTHONNOUSERSITE=1
source /opt/ros/humble/setup.bash
source /home/ubuntu/.venvs/eso-simple-quadcopter-m2/bin/activate
python3 -m pytest test/pregme -q
# 期望：46 个原有用例 + 新增全部 passed，0 failed

python3 -m pytest test/pregme -q -W error::RuntimeWarning
# 期望：同样全 passed（严格模式，禁止 RuntimeWarning）

# 2) 生产代码回归（证明没碰 src/）
source /home/ubuntu/px4_ros2_ws/install/setup.bash
colcon build --symlink-install
# 期望：Summary: 4 packages finished

colcon test --event-handlers console_direct+
colcon test-result --verbose
# 期望：22 tests, 0 errors, 0 failures, 0 skipped  ← 数量必须仍是 22

# 3) 黄金向量可重复
python3 -m tools.pregme_reference.generate_golden_vectors \
    --output /tmp/regen.npz
cmp /tmp/regen.npz test/pregme/data/position_eso_golden.npz && echo IDENTICAL
# 期望：IDENTICAL（若 git_dirty 变化导致差异，说明 npz 内含可变元数据，需把 git_dirty 移出或固定）

# 4) 变更面
git status --short
# 期望：仅以下 8 项（前 7 项是本 PR 的产物）
#   M docs/m2_reproduction_report.md
#   M docs/test_matrix.md
#   M tools/README.md
#   新 tools/pregme_reference/eso.py
#   新 tools/pregme_reference/generate_golden_vectors.py
#   新 test/pregme/test_eso.py
#   新 test/pregme/data/position_eso_golden.npz
#   ?? docs/m2_pr2_position_eso_plan.md   ← 本计划文件，开工前就已存在，不是你的改动
# 若出现其它任何文件（尤其 src/ 或 config/ 下），立即停下检查。

# 5) 锚点未漂移
sha256sum config/paper_default.yaml config/m2_fixture.yaml
# 期望：
# 6f7559bad4f0f3e28a81b2cbfa0d552bc51c8b024d6b509a1bb0bd7780b2bf8b  config/paper_default.yaml
# d776911e54a1f35c2c61e876298bfb9ce9de9735159efd05a93998e7de1769fe  config/m2_fixture.yaml
```

---

## 11. 提交规范

两个提交，顺序如下：

```
03 docs: add M2 PR2 implementation plan
04 test: add position ESO reference with golden vectors
```

- `03` 只提交本文件 `docs/m2_pr2_position_eso_plan.md`（它在你开工前已存在，先单独入库，避免混进代码提交）。
- `04` 提交第 6 节的全部交付物。

对应 `Quadrotor_PreGME_软件实现与代码推进规划.md` §13 的 T03。

---

## 12. 已知坑（踩了会浪费一轮）

1. **pytest 必须走 venv**。直接 `python3 -m pytest` 会因 `~/.local` 里的 NumPy 2.2.6 与系统 pytest 6.2.5 冲突，报
   `ModuleNotFoundError: No module named '_pytest.scope'`。
   必须 `export PYTHONNOUSERSITE=1` + `source /home/ubuntu/.venvs/eso-simple-quadcopter-m2/bin/activate`。
2. **时间戳单位是微秒**。与 PX4 及 `PregmeStatus.timestamp` 一致；不要用秒做浮点减法（epoch 量级下 1e-7 s 精度损失会污染 `dt`）。
3. **A-01**：带单位的误差直接代入指数函数，不加归一化尺度。不要"顺手"归一化位置误差。
4. **不要断言稳态观测误差为 0**。ESO 的稳态误差 `e*` 非零，正确判据是 `α·g(e*)/ε = Δ`。
5. **`Δ̂` 与差分不等价**（见第 4 节）。写成等式会让 M2-ESO-02 自证循环。
6. `noisy` 工况的随机种子必须固定，否则黄金向量不可复现。
7. 若 `cmp` 发现 npz 不可逐位复现，先检查 `metadata_json` 里是否混入了时间戳之类每次变化的内容；`np.savez` 本身对相同输入是确定的。

---

## 13. 完成回报（按此格式，便于验收）

```
## 变更清单
<每个文件 + 一句话>

## 测试结果
- pytest: <passed 数> passed, <failed> failed（含严格模式）
- colcon test-result: <N> tests, <E> errors, <F> failures   ← 必须 22/0/0

## 锚点校验
- paper_default.yaml sha256: <值>   ← 必须等于 6f75...
- m2_fixture.yaml sha256: <值>      ← 必须等于 d776...

## 黄金向量
- 路径、样本数、git_head 前 8 位、是否逐位可复现

## 偏差与未决项
<与计划不符之处，逐条说明；没有就写「无」>
```

---

## 14. 明确不在本 PR 范围内

| 事项 | 归属 |
|---|---|
| 姿态 ESO（式 14） | T04 / PR3 |
| 位置滑模与控制律（式 8-9） | T05 / PR4 |
| C++ `pregme_core` 实现、`algorithm_ready()` 置真 | M3 |
| 节点接入 ESO、状态主题扩展 | M4 |
| 控制饱和、变化率限制、分配器验证 | M6 |
| 四旋翼 SITL 链路 | M8（另立） |

以上任何一项在本 PR 中出现即视为越界。
