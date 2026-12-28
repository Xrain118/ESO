# 三元矢量飞行器 PreGME · M1 验收报告

**G1 通过，范围为共用公式追踪、已有参考曲线和黄金数据。Tri M1 接口冻结通过。** 2026-12-28 在 WSL Ubuntu 完成。依据项目规划第 7 节 M1 退出条件和第 15 节 G1 三项证据分别判定。共用公式证据来自当前 ESO 已有资产，Tri 接口另用原版与 DDS 增量版目标文件及合成 ROS 2 输入验证。未生成新黄金数据、未开展 Tri M2。此结论不授予主动控制、上机或飞行许可。

**坐标沿用提供的 Tri 实际源码。** 位置、速度、加速度、原生推力及推力残差用 NED。角速度、力矩和力矩残差用 FRD。姿态将 FRD 映到 NED。**移动时 X/Y 同为 NaN 可表示未锁定水平位置。** 保留原值和速度参考，不计算缺失轴的位置误差。当前节点仍按参考不完整暂停位置影子，重锁后重新初始化。

## 交付与判据

|项目|判据与证据|结果|
|---|---|---|
|[公式追踪](tri_m1/formula_traceability.md)|[论文 v1](https://arxiv.org/pdf/2512.22957v1) 式 (1)–(24) 及包络逐项对应变量、单位、坐标、初值、函数和预期，明确 RK4、保持、奇异点、限幅与证明适用条件|通过|
|[原生信号契约](tri_m1/uorb_contract.md)|八路字段、两种时基、有效位、重置、非有限、移动与重锁、分配器身份及所有权|通过|
|[参数字典](tri_m1/parameter_dictionary.md)|34 个显式 ROS 声明和 `use_sim_time`，给出类型、范围、默认及联合拒绝条件。分开论文、模型、机载及占位配置|通过|
|[C++ 接口](../src/pregme_core/include/pregme_core/tri_contract.hpp) 与 [测试](../src/pregme_core/test/test_tri_contract.cpp)|分离原生坐标和异步时间戳，锁定、双 NaN、非法字段三级判别。3 个 gtest 及编译期类型隔离|通过|
|既有参考曲线与黄金数据|原有 4 份向量、两路闭环序列、4 组 PNG/SVG 的清单、来源、数值与水印复核。未把四旋翼接口或夹具参数移作 Tri 实测值|通过|
|只读与复现|最终代码两次独立构建、测试、主机回代和本机回放，无控制发布者|通过|

## 来源与保全

- ESO 起点 `d600dd3f5f5946d3f0266ab270fc907795d7e688`，分支 `codex/dragonfly-pregme-migration`。以 [G0 报告](tri_m0_baseline_manifest.md) 收尾现场为准，保留已有未提交文件。使用 `docs/tri_m1/` 区分旧版 FRD 文档，避免覆盖已改动的 `docs/uorb_contract.md`。本次仅增加文档、接口及单测，在 `pregme_core/CMakeLists.txt` 注册测试。节点、参数、数学实现、DDS 补丁均未改动。
- `E:\subjects\PX4-Autopilot-Tri` 对应 `/mnt/e/subjects/PX4-Autopilot-Tri`。`tri-restore`、v1.16.0、`6ea3539157ca358c70a515878b77077af7d4611d`。按磁盘字节、模式、索引与子模块核对 38,456 项，含根仓库 26 改、60 未跟踪及 35 个递归子模块。`before/tri/files.tsv` 摘要 `a51ed3a89e1ab020fc17d13186920452cbc998de30271012144d0014ad1c0f4c`。与 M0 及本轮复核一致。Dragonfly、外部 FRD 树与 px4_msgs 同样核对，无原树写入。
- `ESO-simple-quadcopter@a74384fab908635cebf168765cf49620a139f316` 仅用于对照流程、公式及数据。其原生推力为 FRD，未沿用该定义。`audit/tri/` 保留与实际清单核过 SHA-256 的关键源文件，`audit/m0/` 保存行号和 DDS 表，`audit/quadcopter/` 保存流程对照。论文原件及逐页取证在 `source/`，PDF 与项目记录的 SHA-256 一致。
- 工作树清单、覆盖层和最终构建输入见 `before/`、`frozen/`、`final/before/`、`final/regression/ESO.inputs.tsv`。最终隔离构建 133 个输入逐项一致，排除原有无关 Windows 快捷方式。单独检出本次提交不会包含用户未提交的 Tri 迁移文件，复核应使用归档输入。

## 两项关键核验

**1. 推力只在分配器内部转机体。** 从 `PositionControl` 追至姿态环、角速率环和 `ControlAllocationTriVector`。M0 两套编译产物分别重链接外部 gtest，测试单元单独开放私有成员，未运行 PX4 主程序。显式选择位置控制 Tri 分支，在期望偏航 90° 时读得推力 (0.010204, −0.005102, −0.400271)，`thrust_body` 三分量保持不变。固定分配量并给回代姿态增加 90° 偏航，东向 0.094388 变为北向 −0.094388，FRD 偏航力矩 0.519096 不变。另在 ROS 输入中保持 NED 指令不变，水平、偏航 90°、倒置三次均得到 (3.0625, −1.53125, −2.44335) m/s² 和 (4.75, −9.5, 12.5) N·m。验证了无二次旋转。

**2. 解除水平位置锁定后不得虚构位置目标。** `StickAccelerationXY::lockPosition` 在移动中释放双轴，停止后锁到新位置 (2.4, −3.2) m。单独调用 `PositionControl::update` 时，双 NaN 且水平速度 (0.25, −0.125) m/s 可返回成功，输出加速度有限，位置仍为 NaN。单轴缺失或水平控制参考全部缺失的反例遭拒。该现象来自原生位置环，不能仅凭双 NaN 推断链路损坏。

ROS 2 域 163、164 先验空图再回放未解锁的 POSCTL 合成八路。每模式 16 个阶段，逐阶段查订阅、发布者、状态、换算及事件。以下为稳定取样，恢复配对过程中另有短暂 `observer_timing` 事件。

|阶段|有效位 / 故障位|模式 1 位置 ESO 样本戳（首轮，µs）|期望与实际|
|---|---|---|---|
|锁定、偏航、倒置|255 / 0|1050000、1100000、1150000|换算与姿态无关|
|移动、持续换向、制动|223 / 2304|0|双 NaN 原样保留，速度有限，换算失效|
|重锁|255 / 0|1350000|新参考恢复，已重新初始化|
|单 X、单 Y、双无穷、坏 vx、坏 z、坏加速度、坏偏航、坏偏航速率|223 / 2304|0|全部拒绝，不能沿用旧估计|
|恢复|255 / 0|1800000|重新初始化后正常采样|

模式 1 三次初始化的实际位置戳为 1030000、1330000、1780000 µs，首拍 dt 和创新均为零。模式 0 无 ESO 更新，两模式姿态 ESO 均未启动。**新分类器是接口层判据**，现有状态话题仍以相同的 2304 报告未控位置和异常参考。不能据此宣称运行节点已区分两者或具备移动中连续观测能力。

## G1 共用证据

`test/pregme/data/` 两份 ESO 各 1,201 样本，两个控制向量集各 3 样本，姿态控制用 v2。四个 CSV 与四旋翼工程指定提交内容逐字节一致，C++ 对照和 Python 既有检查通过。闭环序列及曲线取自本机既有 `/tmp/pytest-of-ubuntu/pytest-190/{closed_loop0,figures0}`，已复制到 `inherited/`。核验 ESO 清单、计算源文件、两路 CSV、绘图文件和水印 `FIXTURE:m2_fixture_v1:964ca70ac47d`。仅继承匹配当前 ESO 的既有成果，未执行生成器重做参考集。

|通道|样本与初始误差绝对值|最小包络余量 / 下限|末拍最大绝对误差 / 上限|
|---|---|---|---|
|位置|1,601，(0.8,0.8,0.8) m|0.02835544 / 0.02 m|0.00556229 / 0.01 m|
|姿态向量部|1,601，(0.14943813,0,0)|0.05983139 / 0.05|0.00016010 / 0.00030|

每路 0–16 s、10 ms 步长。两通道 z、s 初值均为零。参考图见 `inherited/figures0/m2_{tracking_envelopes,sliding_vectors,eso_estimates,control_inputs}.png` 及同名 SVG。该结果只证明给定数据和公式回归符合阈值，未验证 Tri 闭环动力学或连续时间定理的实机前提。

## 测试、问题及复核

证据根目录 `R=/home/ubuntu/Dragonfly_work/tri-m1/20261228T031917Z-CvIm45`，独立复核目录 `D=../recheck-4dJUW628`（相对 R）。`steps.tsv` 索引命令、退出码、耗时和 UTC 时间，日志同名 JSON 记录完整参数和工作目录。

|检查|本轮结果|原始证据，相对 R|
|---|---|---|
|初态与现场比对|五库对齐 M0，外部四库复核一致|`logs/01-inventory.log`、`logs/22-audit.log`、`logs/23-verify.log`|
|修改前回归|4 包，86 项，0 失败|`logs/05-build.log`、`logs/06-guard.log`、`logs/07-results.log`|
|最终两轮|各 4 包，colcon 各 90 项，控制包 35、核心包 55，0 错误、失败或跳过|`final/logs/17-build.log`、`18-guard.log`、`19-results.log` 及 D 下 `logs/results.log`|
|PX4 主机函数测试|每轮原版和增量版各 3/3|`logs/10-host.log`、`logs/11-host.log`、`host-{10,11}/tests.xml`，D 下 `host-{original,dds}/tests.xml`|
|离线回归与曲线|最终两轮各 108 通过，排除 4 个再生成或导出用例。两个曲线模块另执行 8+3 项既有数据检查，未运行重绘测试|`logs/24-final-tests.log`、`final/readonly.xml`、`logs/25-final-curves.log`，D 下 `logs/{readonly,curves}.log`|
|只读隔离|每轮 2×16 个阶段，`/fmu/in/` 发布者与监视的控制消息数均为 0|`logs/{20-graph0,21-graph1}.log`，D 下 `logs/graph{0,1}.log`|
|独立重跑与交叉复核|M0 两套构建的 77 个清单项通过校验，所有步骤通过|`logs/26-repeat.log`、`logs/27-review.log`、D 下 `checked.log`|

保留三次失败及修正记录。`08-host` 的测试编译参数顺序错误、`09-host` 缺 `SlewRate.hpp` 路径，均只改外部测试驱动。`12-curves` 汇总误用位置列 `rho_x`，修正为 `rho_ned_m_x`，原 11 项断言和补充统计复查通过。常规安全回归含对主动模式的拒绝测试，实际模式始终为 0 或 1，未启用主动控制。

### 复核命令

WSL 需保留 R、相邻 D、M0 两个构建目录及已安装的 Humble、px4_msgs。`EVIDENCE.sha256` 共 5,353 个文件，清单 SHA-256 为 `5acac95c39736d9e5335c9919ecc1b55a4871b9f77b5ce9a44172e46b4b6489b`。`DELIVERY.sha256` 另封存交付物与提交回执。

```bash
set -e
cd /home/ubuntu/Dragonfly_work/tri-m1/20261228T031917Z-CvIm45
sha256sum --quiet -c EVIDENCE.sha256
sha256sum --quiet -c DELIVERY.sha256
# 新建同级临时目录，按输入清单重建并重跑，保留原证据
scripts/reproduce.sh
```

## 遗留与建议

1. 现场缺 Tri 专用 POSIX 启动项和匹配模型。尚无真实分配器选择、八路实时频率和移动重锁时长证据。后续在 Dragonfly 隔离侧补同次启动身份记录及原生运动回放，复核残差与时间对齐。
2. 双 NaN 的运行告警仍与损坏数据共用故障位。后续先审查是否单列诊断及观测准入，再决定是否允许移动期间仅位置 ESO 连续工作。继续禁止用虚构目标驱动跟踪。
3. 实测质量、惯量、收敛界、饱和及速率限制仍缺。后续若获授权进入 M2，优先建立 Tri 专属有效与拒绝样例，保留独立姿态与侧向推力组合及双 NaN 分段边界，禁止以论文或分配器常量冒充实测值。

**本次止于 M1。** 未修改原始 PX4 源码，未启动 Tri SITL 主程序，未操作实机，未推送。
