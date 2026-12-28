# Tri PreGME M2 论文公式级验收报告

**M2 离线验收通过，止于 M2。** 2026-12-28 在 WSL Ubuntu 完成。按项目规划第 7 节 M2、第 9.1 节与第 16 节，位置通道完成标称数值复现，姿态通道完成合成惯量下的结构、符号和量纲核验。全部 135 项 Python 测试通过，独立重跑逐字节一致。两路各 1,601 拍均在开包络内。**位置全段单一误差界未满足定理的充分条件**，见下文。结论限于给定离散样本，不授予主动控制或飞行许可。

未修改原始 PX4、生产 C++、ROS、参数、补丁或飞行输出。未启动节点、PX4 主程序、SITL、HIL 或硬件。机载默认仍为模式 0、输出关闭，`algorithm_ready()` 为 false。没有生成 C++ 向量或开展 M3。

## 依据与交付

- ESO 起点 `785880e96722447394faa996e9d359a66e320630`，分支 `codex/dragonfly-pregme-migration`。[M1 报告](tri_m1_acceptance.md)、[公式追踪](tri_m1/formula_traceability.md)、[原生信号契约](tri_m1/uorb_contract.md)优先于旧工作区摘要。已核实 `formulas_frozen: true`、论文 v1 原件和第 3–8 页，原件 SHA-256 为 `790069c4f56680fa0b937d67854beaff2057f74de847f159d3a825d2b63aa4a9`。
- 参照 ESO-simple-quadcopter `a74384fab908635cebf168765cf49620a139f316` 的 PR1–PR4、T06 顺序。复用 ESO 现有双精度内核，重新生成全部数据。四份共用入库 CSV 与该提交逐字节一致。未引入四旋翼原生推力映射。
- [Tri 离线接口](../tools/pregme_reference/tri.py)、[生成入口](../tools/pregme_reference/generate_tri_m2.py)、[绘图](../tools/pregme_reference/plot_reproduction.py)、[专项测试](../test/pregme/test_tri_m2.py)构成本轮代码。没有新增运行参数。回滚时单独反向撤销本里程碑提交即可，不涉及固件。
- [总清单](../test/pregme/data/tri_m2_manifest.json)固定 16 个输入和 56 项产物摘要，文件名相对证据目录的 `data/`。[Tri 算例](../test/pregme/data/tri_cases_v1.json)、[六轴投影](../test/pregme/data/tri_projection_v1.csv)、[指标](../test/pregme/data/tri_metrics_v1.json)及七张 PNG 入库。全部 CSV、JSON、PNG、SVG 和生成记录均封存。

|公式与检查|实现及证据|
|---|---|
|式 (1)–(4)、(6)–(7)、(13)–(14)|`equations.py`、`eso.py`、`attitude.py`。零输入、已知输入或力矩、常值、阶跃、正弦、噪声、初值偏差、复合扰动各两路，16 份 CSV 共 40,216 拍。逐行检查时间、状态、有限性、创新及原双指数式与稳定等价式|
|包络及式 (5)|`envelope.py`。逐轴解析值与两阶导数，五点差分核对。首拍 β、β̇ 取跟踪误差及其导数，0 < c < 10⁻⁶ s⁻¹ 时用极限，c ≤ 0 拒绝|
|式 (8)–(9)、(15)–(21)|`control.py`。位置 v1 与姿态 v2 各 3 例，含悬停、扰动、非共轴动态参考。SO(3) 中心差分及刚体项独立展开，退化力方向、非正定惯量、q₀ ≤ 10⁻⁸ 等拒绝|
|式 (10)–(12)、(22)–(24)|`test_every_projection_and_sampled_inequality` 用刚体动力学重算两路瞬时滑模导数，逐拍检查闭环恒等式与 V̇ 上界，绝对容差 10⁻¹³。另查 z、三角不等式及审查 B 的严格边界|
|Tri 坐标、限值与分段|6 组力与力矩、16 个分段事件。另查 X/Y 的 4×4 组合、其余九个标量逐项异常、采样间隔端点、重复、倒退、越界、重锁及开包络触边|

## Tri 坐标核查

以 `/mnt/e/subjects/PX4-Autopilot-Tri` 的 `tri-restore` 实际工作区为准，v1.16.0，基提交 `6ea3539157ca358c70a515878b77077af7d4611d`。根仓库含 26 个修改、60 个未跟踪文件。35 个递归子模块在内共 38,456 项，前后清单与 M1 一致，SHA-256 为 `a51ed3a89e1ab020fc17d13186920452cbc998de30271012144d0014ad1c0f4c`。关键源文件逐字节比对后存入 `px4/`。

1. `PositionControl.cpp:225–233,296–304` 产生 NED 推力，姿态环和角速率环沿用 `thrust_body`。分配器 `ControlAllocationTriVector.cpp:65–143` 内部才以 Rᵀ 转机体，回代以 R 转回 NED。R 从实际 FRD 映到 NED。力矩与角速度在 FRD。按 `ControlAllocator.cpp:629–636`，推力残差 NED、力矩残差 FRD，均为指令减回代，未作为外扰注入。
2. 论文式 (9) 输出 T_vec，物理力为 −T_vec。离线六轴列先写 −T_vec/(8×24.5)，后写 τ/(38,38,25)，与 PX4 分配器内部顺序相反。保留未裁剪值，逐轴标记绝对值大于 1 及正下向需求。原生输入换算才用 24.5·(x,y,min(z,0))+(0,0,9.80665) m/s²。分配器 8 kg 不替代论文 7.72 kg。投影只作诊断，不回灌标称闭环。
3. 水平、偏航 90°、倒置均得到归一化推力 (0.125,−0.25,−0.5)、已知加速度 (3.0625,−6.125,−2.44335) m/s² 和力矩 (4.75,−9.5,12.5) N·m。机体力诊断随姿态旋转。式 (15) 单独核对，Tri 不将合力强制投到机体 Z 轴。v2 运动学沿用 E=RdᵀR 和 Eᵀωd，动态参考显式给定角速度与角加速度。
4. `StickAccelerationXY.cpp:202–221` 的双 NaN 表示可能未锁定。移动、换向、制动均保留原始速度，禁止补位置、求误差或跨段积分。重锁到 (2.4,−3.2) m 后 h=v，创新、z、s 为零。无效行结果为 JSON null，原始异常输入用字符串保留。此处使用预配对合成样本，S 决定积分步长，T 单独检查。未验证异步链路、分配器运行身份或实机重锁时长。

## 闭环结果与偏差

采用论文第 8 页定点起终点 (0,0,−1.5) → (0.8,−0.8,−0.7) m。期望姿态恒等，初始绕机体 X 轴 0.3 rad。2 s 突加常值扰动，8 s 起叠加三轴 0.5 Hz 正弦。表中进入时刻要求三轴同时严格小于终值半宽，并保持至 16 s 末拍。两路首次进入后均未离开。

|通道|终值半宽|进入时刻|最小包络余量 / 验收下限|末拍最大绝对误差 / 验收上限|触边或越界|
|---|---:|---:|---:|---:|---:|
|NED 位置|0.05 m|2.73 s|0.02835544 / 0.02 m|0.00556229 / 0.01 m|0|
|误差四元数向量部|0.06|1.10 s|0.05983139 / 0.05|0.00016010 / 0.00030|0|

![三轴跟踪误差、预设轨迹与上下包络](tri_m2/m2_tracking_envelopes.png)

[滑模向量](tri_m2/m2_sliding_vectors.png) · [状态和创新](tri_m2/tri_states.png) · [扰动估计](tri_m2/m2_eso_estimates.png) · [论文控制量](tri_m2/m2_control_inputs.png) · [Tri 六轴投影](tri_m2/tri_projection.png) · [失效与重锁](tri_m2/tri_segments.png)

- 位置与姿态扰动估计逐轴 RMSE 分别为 (0.18032,0.13902,0.10724) m/s² 和 (0.03867,0.02958,0.02399) rad/s²。正弦段有滞后。单独单位常扰动工况下，位置 60 s 末为 1.00277019，姿态 Z 轴 10 s 末为 1.01013229，保留前拍保持造成的偏差。
- **定理边界。** 事后取全段样本最大估计误差范数 δ。位置 δ=0.46625845，D=δ/9=0.05180649 m，大于 0.05 m，最小 ρ−|β|−D 为 −0.00180627 m。姿态 δ=0.23806513，同项最小值为 0.05761939。两路均实测满足 |z|≤D 和 |e|≤D+|β|。位置单一界过宽，且阶跃处不具备有界连续导数。没有选取事后收敛时刻、缩小扰动或调整增益来取得证明。
- 进入稳态带后的三维位置误差范数均值为 2.115 cm。论文表 I 定点值为 2.35 cm。此处只复用起终点，机械臂耦合用合成扰动代替，未复现作者原始轨迹、圆形、八字任务或基线排名。两数差异不能解释为性能改善。
- 论文未给出惯量、实际控制周期、饱和及微分策略。沿用 `FIXTURE:m2_fixture_v1:964ca70ac47d`，惯量 diag(0.48,0.48,0.70) kg·m²，周期 10 ms。前拍 y、u 零阶保持作 RK4，当前拍求创新。位置模型恒加速度解析推进，角速度用 RK4，旋转用端点平均角速度的指数映射。噪声单测与数据种子 20261118，标准差 10⁻³ m/s 或 rad/s。按 M1 采用编号式 (9) 的 +Kp sp 和加速度项，Kq、Λq 按 s⁻¹。论文参数文件 SHA-256 为 `94e7b5f652d2a213a1756dad0d5513d9e047f2a97a4a06927ea2c67df31e1be7`。
- 投影序列没有逐轴超限或正下向样本。人工边界算例另验这两项。未模拟联合可分配域、执行器饱和或速率，不推断真实力矩幅值、分配余量或硬件安全性。

## 验证证据与复核

证据根目录 `R=/home/ubuntu/Dragonfly_work/tri-m2/20261228T035042Z-9ey4Iw`，独立重跑目录 `D=../repeat-rMnrhr5l`（相对 R）。`steps.tsv` 与 `logs/*.json` 记录命令、UTC、用时和退出码。原始工作区以 `pre/before/eso/` 和 `pre/frozen/eso/` 为准，较晚的 `before/eso/` 已含新增 tri.py。原有改动与未跟踪文件均保留。验证输入另存 `inputs/`。

|环节|结果|证据（相对 R）|
|---|---|---|
|来源、现场与保护|M1 摘要和交付回执通过，Tri 前后全清单一致，ESO 原有无关文件无改动|`logs/01–04、06–07、14–15` 对应日志，`source/`、`px4/`|
|修改前、试生成及专项|123 项通过，试生成和首次 11 项专项均保留，随后补充充分条件等号测试|`baseline.xml`、`trial/`、`unit.xml`|
|正式及入库回归|两次各 135 项通过，零失败、零跳过。仅排除 M3 头文件导出测试|`tests.xml`、`delivery-tests.xml`、`logs/13-final.log`、`logs/19-in-tree.log`|
|生成与独立核对|系统 NumPy 1.21.5 的姿态 v2 仅 coupled_motion 的 qv_dot_2 差 1 ULP。原版 NumPy 2.2.6 逐字节复现 CSV 和清单|`data/`、`numpy226/`、`logs/11-source-bytes.log`、`logs/16-review.log`|
|封存输入重跑|另 135 项通过，57 个文件含总清单全部字节一致|`logs/17-repeat.log`、`logs/18-recheck.log`、D 下 `tests.xml` 与 `SHA256SUMS`|

总产物清单 SHA-256 为 `b74f86692b962b8e38bd7cffc58b45e6c6a03e0382bf087e90d711179fe4fecb`。主证据清单含 965 个文件，SHA-256 为 `c3b1d0d19cafd2bee1e24661703e6e548d6e4c95e3e6c0f6be26474339dd75c3`。交付清单另含报告和提交回执。

在 WSL 使用系统 Python 3.10.12 和 [冻结依赖](../tools/pregme_reference/requirements.txt)。复核脚本创建全新同级目录，不覆盖原证据。

```bash
set -e
cd /home/ubuntu/Dragonfly_work/tri-m2/20261228T035042Z-9ey4Iw
sha256sum --quiet -c EVIDENCE.sha256
sha256sum --quiet -c DELIVERY.sha256
(cd ../repeat-rMnrhr5l && sha256sum --quiet -c SHA256SUMS)
scripts/reproduce.sh
```

也可在仅有 ESO 仓库的环境重建产物和复核摘要。

```bash
set -e
cd /home/ubuntu/ESO
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
out=$(mktemp -d)
python3 -W error::RuntimeWarning -m tools.pregme_reference.generate_tri_m2 --output-dir "$out/data"
cmp test/pregme/data/tri_m2_manifest.json "$out/data/tri_m2_manifest.json"
python3 -m pytest -p no:cacheprovider -v -W error::RuntimeWarning test/pregme \
  -k 'not test_m2_gold_eso_cpp_headers_match_frozen_csv' --basetemp="$out/tests" --junitxml="$out/tests.xml"
```
