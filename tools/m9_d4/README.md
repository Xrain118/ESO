# M9-D4 主机离线工具

在 WSL Ubuntu 项目根目录运行。只读文件，不加载 ROS 运行时。使用 Python 3.10、NumPy 1.26.4、PyYAML、rosbags 0.10.11、pyulog、mistune 3、g++ C++17、Eigen3。依赖当前机器已有 D1 Python 目录、同级 ESO-m9-d0 源码树、两代 px4_msgs 及本机历史归档。不要使用系统与用户 NumPy 混搭的 Matplotlib。图形由本工具直接写 SVG。

[冻结合同](../../docs/m9_d4_acceptance_contract.md) · [采集设计](../../docs/m9_d4_mode1_recording_requirements.md) · [验证报告](../../docs/m9_d4_acceptance_report.md) · [字段字典](schemas/dictionary.json) · [机器合同](schemas/contract.json)

## 本机复现

```bash
cd /home/ubuntu/ESO-simple-quadcopter
export PYTHONPATH="$PWD/output/m9-d1/deps" OPENBLAS_NUM_THREADS=1
bash tools/m9_d4/repeat.sh
```

脚本在新的 output/m9-d4/repeat.* 下生成专项测试、人工 L3、M0、六轮 D0、T10、G5、D2、全 D3 和三个单场报告。最后生成 index.html、index.csv、verification.json。校验已有全部原件与合同以及独立执行 D1–D2 回归可用下列命令。回归中原有的 D0 配置读取探针使用原隔离机制，仅回环、私有 IPC 与共享内存。D4 自身不调用节点。

```bash
sha256sum --quiet -c output/m9-d4/baseline/original.sha256
sha256sum -c output/m9-d4/baseline/contract.sha256
R=$(mktemp -d output/m9-d4/offline.XXXXXXXX)
python3 -B -m tools.calibration --out "$R/regression" test
python3 -B -m tools.m9_d4 test --out "$R/tests"
p=$(dirname "$(find "$R/tests" -name events.csv -print -quit)")
python3 -B -m tools.m9_d4 run --input "$p/events.csv" --profile "$p/P1.yaml" \
  --evidence "$p/evidence.json" --phases "$p/phases.csv" --out "$R/example"
```

最后一个命令预期退出 3，人工逐拍完全一致仍缺独立实测。每条运行命令也保存在对应 manifest.json。检查一个输出时进入该目录执行 `sha256sum --quiet -c SHA256SUMS.txt`。目录须全新、位于当前工作区 output/m9-d4 下，不能在输入内或已封存运行目录内创建。输入及输出支持空格、中文和长路径。

```bash
python3 -B -m tools.m9_d4 inspect --input "$p/status.csv" --out "$R/status"
python3 -B -m tools.m9_d4 audit --input "$HOME/m9-d0-runs/final/trial4" --out "$R/trial4"
python3 -B -m tools.m9_d4 replay --input output/m9-d1.1/delivery/trace \
  --phases output/m9-d1/history/phases.csv --out "$R/T10"
python3 -B -m tools.m9_d4 analyze --input output/m9-d3/series01/standard/deterministic/reference.npz --out "$R/sim"
python3 -B -m tools.m9_d4 report --input output/m9-d3/series01 --out "$R/D3"
```

inspect、audit、replay、analyze、report 和 run 共用完整管线，防止部分执行被误当作通过。test 为专项测试入口。--contract 仅接收与冻结版相同的摘要。退出 0 为已执行检查通过或测试套件成功，1 为运行、解析或文件错误，2 为硬合同失败，3 为证据不足或未评价，4 为仅警告。命令行语法错误沿用 argparse 的 2。判定详情以 verdict.json 为准，进程退出码没有实机授权含义。无真实标定时常规完整审计不会输出全项通过。

## 输入边界

- ROS 2 bag 用目录、.db3 或 .mcap 交给 rosbags Reader。已验证 T10 SQLite 目录。新 v1.18 以固定 ROS 名和实际 .msg 解析，未提供真实 v1.18 Mode 1 bag，也没有独立 MCAP 样本。原始 PX4 ULog 读取实例 0，已验证 G5。按发布时刻稳定排序，平局保留读入顺序。ULog 相同时间的跨流顺序不代表节点回调。G5 与 T10 只在摘要匹配时采用旧 x500 配置。额外记录电池、电机、执行器、ESC 和着陆状态。
- M0 读取封板指定 ZIP 内 long.z，验证归档 SHA-256，使用单调半开正式窗，前三个对时见证仅预热。D0 直接传各 trial 目录，以固定字段解析发送端、图、阶段和注入时间，核 D0 摘要清单。缺少 injections 或数值载荷时不补。D1.1 可传 trace 或 dds 子目录。D2 传 delivery/study，重新运行冻结输入研究。D3 传 series01 或同名 JSON 与 NPZ 之一。批量复验每个计划，reference 用于时序图，其他场景可单独输出。
- CSV 用 UTF-8，首行字段名，按记录顺序。无 topic 时按状态表解释。topic 为字段字典中的短名或固定完整路径。数组可写双引号包裹的 JSON 数组或按 xyz[0] 等连续展开。布尔用 0/1 或 true/false，时间戳及序号为十进制整数。空格表示文本，空字段表示未提供。不能稀疏补零。只读事件和状态样例由 test 在新目录生成。P1 使用 D0 YAML，禁止用合成 YAML 代替实测。
- 外部阶段表使用 phase,start_us,end_us,domain，左闭右开，domain 与输入清单完全一致。T10 支持历史 phase,sim_us 相邻边界。只有独立载荷记录或人工事件可给加载、卸载名称。自动候选使用状态、着陆、速度和角速度等字段。候选可重叠，不构成实际飞行确认。

## 旁车与证据等级

--evidence 为 JSON。人工样例见测试产物。sha256 是输入文件基本名到原件摘要的映射。identity 从合同枚举中选取。缺少可靠依据时为 unknown，身份冲突拒绝升级。硬件项要求 vehicle、session、method、software、messages、reviewer、binary_sha256，Mode 1 还要求实测 P1 及 profile_sha256 和活动状态证据。旁车只能记录审查人提供的证据，哈希不能认证来源。不得用合成数据改名或仅凭标签建立硬件结论。

写端旁车提供 process_start_us、process_end_us、lifecycle_complete 和 publishers 数组。每项包含 publisher、event、topic，推荐另附 GID、时间、进程与原始索引。明确的 ESO 所有权使用 eso、pregme_control 或 /pregme_control，事件为 create、publish、destroy 或 message。其他节点必须按实际名称标识，无法关联时写 unknown。图采样和只有接收记录均不足以断言全生命周期无写端。

L1 为状态可见项，L2 为状态与原始输入并存，只有源时间戳集合不构成 L2。L3 另需 CSV 同进程流和旁车 same_process=true、domain=agent_us、session、last_seq。事件字段和保持向量顺序见采集设计。decision 取 mode、pending、trusted、accepted、initialized、integrated、tick、untrusted、duplicate、zero、epoch、sample_after_pub、future、old、regression、pair_or_dt，或对时拒绝原因 protocol、sync_age、offset、RTT、residual、clock、progress、step。无独立记录时不能从审计输出回填。history_clear 若提供则逐条对照。各源域单独运行，本版不提供自动跨时钟拼接。

## 输出解释

- input_inventory.json 包含路径、依赖、摘要、版本、通道分布与字段缺口。CSV 原始行号从 1 开始，不含表头。D3 的事件数组和 tick 按原始 0 基编号。time_audit 的周期、接收周期和时龄为 P50/P95/P99/max，单位 μs，nearest rank。coverage 是未见已知异常的记录比例，另用 field_complete 报字段覆盖。空值不代表零。
- callbacks、guard、safety_audit、pairing_audit、observer_replay、visible_compare、unmatched、fault_events、recovery、anomalies、nonfinite 等表按证据生成。未观测的通道不造记录。C++ D2 桥返回 known、创新与扰动，h 用同拍 double 测量减创新还原，与 Python RK4 状态核对。相同历史下的公式误差与节点可见差值分离。不同端点、历史和重置路径不能当成公式错误。重算过程未读取估计作为选样依据。
- phases.csv 附依据与排除原因。metrics.json 用总体标准差、绝对百分位、最小二乘漂移和 Pearson 相关。相关仅以同域之前的辅助采样配对，最大间距分别为五路 150 ms、分配 250 ms、电池 500 ms。通道常数或少于 8 点无相关。可见端点间距与名义周期差用于估算空缺，并不等于内部失效时间。PSD 只在最长连续段内做均匀网格插值和去均值 Hann 单边谱，高频 RMS 取 0.3–0.5 倍采样频率。无真值不报真实外扰误差。
- D3 逐场表 trials.csv 用产生拍连接物理状态，external 为 F/m 或完整 J 求解的角加速度，equivalent 为实际加速度减本拍已知输入。误差为估计减相应目标。total、steady、remaining 分别用 [4,24)、[13,16)、[21,24) s。主列为模长 RMSE，后缀 mae 为模长 MAE。response.csv 按主轴报加载、10% 首达、10–90% 上升、5% 稳定、超调比例、卸载残余和有限窗最小二乘幅比及相角度数。脉冲加载一秒。提前终止记录不作完成场。D3 复位表可有多次清空后才出现下一次积分。
- 报告图表同时保存为 SVG 和内嵌 HTML，稠密信号取分箱极值用于显示，单独空图说明缺项。evidence_coverage.csv 和 verdict.json 给出判定依据。每个单独输入的 tool_verification 为 NOT_EVALUATED，独立套件状态见 tests/manifest.json 和跨运行 verification.json。

