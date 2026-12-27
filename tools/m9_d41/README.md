# M9-D4.1 主机逐拍诊断

[合同](../../docs/m9_d41_contract.md) · [报告](../../docs/m9_d41_report.md)

仅用于 WSL Ubuntu、ROS 2 Humble、v1.18 消息集和合成 P1。保留同级 ESO-m9-d0 于 c67955e，沿用 ESO-simple-quadcopter 中冻结的 tools/m9_d4、tools/calibration、output/m9-d1/deps 和本机 D0 报告所列依赖。不要单独运行节点或注入器。脚本仅通过 D0 隔离器创建 ROS 进程。诊断目标不安装，无启动文件、服务或外部发布接口。

## 复现

在派生工作区根目录执行以下命令。第一条新建批次，独立构建、对照关闭、三轮正常、三轮故障、压力、原版 D4 和 D4.1 复算及反例。第二条只读已录原件，在新目录重新生成明细，不启动 ROS。归档解压后的 raw 也可作第二条首个参数。正常与故障回放的更新数会随调度变化。

```bash
bash tools/m9_d41/repeat.sh
bash tools/m9_d41/recheck.sh "$HOME/m9-d4-1-runs" "$(mktemp -d)/review"
```

复验成功退出 0。内部 D4 原版 CLI 返回 3 表示仍有证据不足，外层逐项核对 B1/B2、C、D、E、F、G、计数、完整性和身份。运行错误、缺件或矛盾抛错退出，未完成批次不产生有效 totals.json。失败目录留作调查。SHA-256 检查内容一致性，不认证采集人。接收外部归档前还应核实来源。

另行回归可在新目录执行。D1 至 D4 使用私有工具副本并保持历史数据只读。D0 配置探针自带隔离。

```bash
set -eo pipefail
B=$(mktemp -d)
for v in sitl c2j shadow; do bash tools/m9/d0_build.sh "$v" "$B/$v"; done
bash tools/m9/run_d0.sh "$B/shadow/install" "$B/d0"
bash tools/m9/d0_isolate.sh 118 "$B/python" bash -ec 'cd "$REPO" && python3 -B -m pytest -q -p no:cacheprovider test/pregme'
M=$HOME/ESO-simple-quadcopter
cp -a "$M"/{tools,config,test,docs,src} "$B/"
cd "$B"
mkdir -p output/m9-d4
for v in m9-d1 m9-d1.1 m9-d2 m9-d3; do ln -s "$M/output/$v" output; done
export PYTHONPATH="$M/output/m9-d1/deps" OPENBLAS_NUM_THREADS=1
python3 -B -m tools.calibration --out output/regression test
python3 -B -m tools.m9_d4 test --out output/m9-d4/tests
```

## 记录格式

- 头部按 Python struct 小端 `<8s16s19s15s64s64sBI` 写入魔数、随机 ID、身份、时间域、P1 规范摘要、layout.json 摘要、初始模式和 PID。所有会话绑定 10 个 .msg 全字段、脚本、二进制及动态依赖清单。布局由 schema.py 按 .msg 声明顺序生成。固定数组连续写，字符串前放 uint32 字节数，不传 C++ 对象内存布局。
- 每帧为 uint32 长度及至多 2048 B 内容。公共项为 decode.py 的 META、KEYS，随后可选 6 组 `<Q3q` 样本和 6 组 double 三元、dt、状态及两布尔量，末尾为单条原消息。mode 无消息载荷，request_present 表示首参数为整数模式，accepted_request 表示整批是否获准，mode 为完成后的有效模式，原始参数负例见脚本和 reject.json。该事件时间仅为进程本地。原始序号从 1 开始，raw_offset 指向长度字所在字节。回调内多次 evaluate 时记录末次门控，先前失效的清空单列。gate_flags 不含状态发布时追加的观察时序锁存。clear_code 为当拍原因，clear_id 累计。无门控事件 gated=false。失败时由 computed 与状态区分未调用和 dt 超限，未完成积分的 dt 不作实际步长。
- samples 以测量、作用量、姿态、上一测量、上一作用量、上一姿态排列。每项为源戳、接收单调时刻、到达预算及限额。空槽全零。source_seq 是独立复验通过后关联的行号，0 表示空槽。used_us、held_us、budget_us 和双钟剩余量由原始槽位直接展开。异常 NaN 保留。D4 CSV 将拒绝的参数批次编码为有效模式未变的 mode 事件，拒收另列。对时拒绝仅对本轮超限 RTT 展开，其他未知拒绝不推断为通过。
- 尾部 `<8s4Q32s` 为 D41END01、总数、写入、丢失、水位、此前全部字节 SHA-256。记录器独占新路径，初始化失败无有效记录，写入失败无合格尾部。守护和观测不读取队列或落盘结果。固定单生产者，不支持多线程执行器。RMW 旁路仅测试使用，预留 16384 项，进程退出写 life.csv 及兼容 publishers.log，跨 PID、写端异常、首尾不闭合或超容量均拒绝。
- 每轮 check 下 events.csv、evidence.json、clears.csv、comparison.csv、verification.json 分别为同序事件、旁车、清空、逐拍差和统计。output/m9-d4 含 D4 原始判定与图表。数值桥直接编译 D0 源码，比较已知输入、创新、扰动和 h，h 由桥的 double 测量减创新恢复。pressure 使用固定长测试载荷隔离测写入，不属于飞行数据。
