# M9-D3 主机数值实验

只在 WSL 的项目根运行。没有硬件、网络、发布者或运行参数导出接口。所有结果的身份均为 synthetic_test_only。实际交付见 [报告](../../docs/m9_d3_simulation_report.md) 和 [实验合同](../../docs/m9_d3_experiment_contract.md)。

## 从头复算

环境为 Ubuntu Python 3.10，系统 NumPy 1.21.5、SciPy 1.8、Matplotlib 3.5、PyYAML、g++ 11 C++17、Eigen 3.4。用 python3 -s 隔离用户目录不兼容的 NumPy 2。图形用 Windows 已有 msyh.ttc。需 D0 源码、现存 D1 快照审计 JSON、两个人工夹具和 D3 合同指纹。完整数值运行约 7 GiB。冻结记录检查脚本与库摘要，单个方案内部不能变更。

```bash
cd /home/ubuntu/ESO-simple-quadcopter
set -euo pipefail
unset PYTHONPATH
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
O=output/m9-d3
T=tools/m9_d3
sha256sum -c "$O/baseline/contract.sha256"
R=$(mktemp -d "$O/repeat.XXXXXXXX")
bash "$T/build.sh" "$R/build"
L="$R/build/d3.so"
python3 -s -m tools.m9_d3.checks "$L" | tee "$R/checks.log"
for phase in smoke pilot; do
  python3 -s -m tools.m9_d3.run "$L" "$R/$phase" "$phase"
done
python3 -s -m tools.m9_d3.freeze "$R"
for phase in standard formal review; do
  python3 -s -m tools.m9_d3.run "$L" "$R/$phase" "$phase"
done
python3 -s -m tools.m9_d3.analyze "$R" "$R/analysis01"
python3 -s -m tools.m9_d3.details "$R" "$R/details"
python3 -s -m tools.m9_d3.audit "$R" "$R/analysis01" "$R/audit01"
python3 -s -m tools.m9_d3.figures "$R" "$R/analysis01" "$R/figures"
python3 -s -m tools.m9_d3.validate "$L" "$R" "$R/verify01" | tee "$R/check_trace.log"
bash "$T/build.sh" "$R/rebuild"
python3 -s -m tools.m9_d3.repeat "$R/rebuild/d3.so" "$R"
```

单阶段中断时，原命令追加 `--resume`，例如 `python3 -s -m tools.m9_d3.run "$L" "$R/formal" formal --resume`。可降低 `--workers 10`。只在同一方案和二进制下继续，原始文件先写临时文件再原子链接，JSON 最后提交。检查已有记录的场景定义和 NPZ 摘要。孤立 NPZ 会重跑并逐数组比较。阶段结束才有 finished.json。正式统计以完整计划和独立审计为准。脚本用 Linux fork，禁用 python -O 以保留校验断言。

现有 D1–D2 原样回归另用其自带依赖，ROS 只用于已有配置回读探针，该探针由 D0 的 d0_isolate.sh 在仅 lo 的独立网络、IPC、私有共享内存和域 91 运行。主实验无 ROS。以下也适合单独核查本次交付，清单从项目根校验。

```bash
R=$(mktemp -d output/m9-d3/check.XXXXXXXX)
PYTHONPATH="$PWD/output/m9-d1/deps" OPENBLAS_NUM_THREADS=1 python3 -B -m tools.calibration --out "$R/regression" test
bash tools/m9_d3/baseline.sh > "$R/files.sha256"
cmp "$R/files.sha256" output/m9-d3/baseline/original.sha256
sha256sum --quiet -c output/m9-d3/SHA256SUMS.txt
```

## 工具结构

- model.py 读取夹具和 D1 快照，调用 D1 effectiveness、normalized、power.fit 与 inverse。四列混控按滚俯偏和正集体量排列。以求解单桨平衡力后反推驱动和指令的方式求配平。各轴静态双向余量由逆映射列在四路可用推力盒中的可行区间给出。曲线插值只改变满推端，夹具两电压的怠速、因子、Q/F 分别相同。
- plant.cpp 独立进行积分。驱动目标先硬限幅再反解，使用指数半步步进，不对非法物理样本作裁剪。每一物理步四个阶段的电机状态为初、半、半、末。100 Hz 控制器按位置误差乘 1.8 减速度乘 2.1 构造所需加速度，投影至机体轴，姿态误差用旋转矩阵反对称部分，角加速度参考为 81 倍姿态误差减 14 倍角速度，用名义惯量做陀螺补偿。无积分补偿，偏载可有稳态位置偏差。闭环只用理想机体状态，不接受 ESO 输出。模式字段 0/1/2 仅代表规定输入、数值 PD、无桨自由体测试，与实机模式无关。
- plan.py 保存全部扫描规则。fixed 重放 reference 的原生指令。open 在 6–16 s 叠加幅值 (0.0005,0.0004,0.001,0.025)，频率 (0.5,0.8,1.2,0.4) Hz。high/low 在 [6,6.4) 指令 h 为 0.999/0.001，滚转 0.004。传感器偏置和漂移在速度 x，陀螺偏置在 y，振动在 z。滤波用当前及过往状态线性内插纯延迟。M0 锚点在 sampling.py，仅重建边际分布。共同延迟施于五路，input 只施于两路指令。15 ms 偏差使指令源戳变早，载荷产生拍保持。五路同拍处理顺序为姿态、推力、力矩、速度、角速度，再到虚拟定时器。
- 路径 A 通过只读编译 bridge/sensitivity.cpp 调 D0，先处理网络之前同步测量，再逐次复算 B 的实际配对。路径 B 的 observe.cpp 接口只接收事件和观测标定。模拟时钟基准 100000000 μs，1 Hz 理想对时，20 ms 清除瞬态失败标志。对齐以接收顺序、源时间和历史自身预算为准，拒收不续期。记录时使用独立有序表复核 SampleHistory 的配对结果，以原调用重建 known，成功更新时要求两套 D0 输出完全相同。双时钟同步推进。D0 节点其余检查未在此五路实验运行。
- run.py 每场保存完整配置、状态、外扰、分母与导数及复位记录。metrics.py 只在路径运行结束后评价。analyze.py 输出跨场景汇总和模型局部秩。details.py 提供逐级增量及时间事件解释。audit.py 从原始记录独立复算总窗和稳态指标、物理平衡、配对时间、失败终点及组统计。validate.py 复跑子样本、异常路径并导出五个 CSV 示例。所有输出写入新目录，未完成的运行保留。

## 数据字典

series01 下按阶段和场景名取同名 JSON、NPZ，读入用 `numpy.load(path, allow_pickle=False)`。每行从 t=0 起按 10 ms 编号。切片采用 Python 左闭右开，SI。命令为无量纲。数组中的空缺只用来区分无输出槽，需先筛选状态。

|数组|列定义|
|---|---|
|plant|0:3 位置，3:6 速度，6:10 wxyz，10:13 角速度，13:17 原生滚俯偏和 h，17:21 混控未限幅，21:25 限幅反解驱动，25:29 延迟目标，29:33 驱动响应，33:37 四桨推力，37:40 电机合力 FRD，40:43 合力矩 FRD，43:46 真加速度 NED，46:49 真角加速度 FRD，49 本拍内最大归一前范数误差|
|input|0:3 注入力 NED，3:6 力矩 FRD，6:9 位置参考，9:13 仅开环使用的 RPYh，13 当拍单桨无效率偏差满推 N|
|external、voltage|前者为平动和转动纯外扰各三列，后者为 V|
|measure|0:13 测量位置、速度、姿态、角速度，13 推力 z 为 −h，14:17 力矩。候选序列中 50 Hz 流仅采偶数拍|
|event、tick|接收、源、发布 μs，流号 0–4 按上述顺序，5 为定时器，4:8 测量或指令载荷。tick 为载荷产生拍，丢帧不在事件中|
|response|0 判定，1 重置原因，2 指令事件行，3 姿态事件行，4:7 known，7:10 创新，10:13 估计，13 实际保持的上次测量事件行。行号 −1 表示无引用|
|direct|时间 × (平动、转动) × 9，依次为同步 A 的 known、创新、估计，未采样槽为 NaN|

各桨反扭矩 FRD z 为 [+, +, −, −] × 0.018 m × 当拍各桨实际推力。物理端点 1100+800×驱动响应，1000 为夹具低端。误差采用 `i = response[:,0] == 3` 且流号对应的事件，先取 `k=tick[i]`。等效量为 plant 对应加速度减 response 当拍 known。上一拍输入从 response 第 13 列反查。两者不混用。实际控制量残差由裁剪前后差左乘 B 的逆矩阵给出。

判定 0 为定时器，1 入历史，2 初始化，3 积分。−1 重复，−2 时龄或戳非法，−3 回退，−4 门控或重启下界，−5 历史待齐，−6 配对失败，−7 dt，−8 历史预算。重置码 1–7 依次为断流超时、保持输入到期、源戳非法、回退、配对失败、dt、其他历史预算。源戳回退检测锁存至新高水位。重置次数按已运行历史被清空计，可能尚未积分。

JSON 的 metrics.NED、FRD 分窗含 external、equivalent，顺序为 xyz、模长。bias 最后一列是均值向量的模，百分位为绝对值。false 指外扰为零的样本，可含卸载余波。窗口无值有 reason，统计 CSV 留空。rate 的分母是终止前计划测量拍数，计入启动和丢帧。age_ms、gap_ms 依次为 P50/95/99/最大，分别按接收和测量源时间减所选指令源戳。outages_s 按计划采样网格，reset_recovery_s 按接收时间到下次积分，未恢复为空。失败记录 duration_s 为保存的采样拍覆盖长度，精确触发时刻见 audit01/independent.json。分组分位数只描述已完成且有有效样本者，拒绝和失败总数保留。
