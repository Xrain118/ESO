# M9-C2-K · V6X 对时台架实测

[打开中文报告](M9-C2-K-Timesync-V6X-20261226-1422.html) · [逐帧数据](results/live/observations.csv) · [分段统计](results/live/segments.csv) · [恢复核验](results/live/bench.json)

实测判定为 **PASS**。含发现期 1803 帧，建信后失信 0 次，异常拒绝 0 次。原固件 CRC 为 AFD16A59。现场回退已完成。

## 离线复核

1. 先从压缩包外校验 SHA-256。解压进入 ESO-M9-C2-K-TIMESYNC-V6X-20261226-1422 目录。
2. 用 Python 3.10 或以上版本运行下列第一条命令即可重新核对，仅读本地文件。第二条命令增加 C++ 原守护交叉检查，需要 g++，编译产物只放在临时目录内。

    python3 -B audit/verify.py
    python3 -B audit/verify.py --cpp

实测代码及证据是 UTF-8 文本。重算范围包括包内 SHA-256、串口原始字节、引导序列、刷写记录、各次参数、板端数据的逐块回读、串口计数增量、控制状态、时钟判据、主要表格和 HTML。复算采用 UTF-8 环境，建议使用 Ubuntu 22.04 或 WSL。包内摘要不覆盖摘要文件自身，外部 .zip.sha256 覆盖整个压缩包。

可选 ARM 回放使用 Python 的 unicorn 2.1.4 和 g++。在本机存有原版发行件时，可运行下列命令。解压后的隔离副本会寻找同级 m9-c1-dds-build-20261216/release 下的原件，未随包复制回退件。若未提供原件，常规检查仍可按已记录的摘要和刷写日志执行。

    python3 -B audit/verify.py --cpp --arm

## 如何读数据

- results/live/metrics.json 给出保护窗和长测的正式段、含发现期段以及两窗强拼的诊断对照。主判决按采集器的两个生命周期分别建信，长测内部 60 段共用守护状态。时间分布使用最近秩分位数。estimated_offset 与 observed_offset 均为带符号微秒。
- results/live/observations.csv 按实际接收顺序保留全部 TimesyncStatus。mono_ns 为板端单调纳秒，wall_us 为接收墙钟微秒，stamp_us 为发布时刻，remote_us 为远端交换时间。残差为 observed_us 减 estimated_us。age_us 为 wall_us 减 stamp_us。step_us 保留符号，峰值统计取绝对值。首帧无步进，不算拒绝。local_stamp_us 是按当前估计还原的发布时间。时龄统计不能外推至其它话题。
- results/live/review.csv 含 RTT 达到 6 ms 或被拒绝的回调及同窗邻帧。relative 为 0 的行是事件本身。results/live/edges.csv 记录 UART0 与 IRQ 36 的实际读数、读数时间范围和增量。同一边界由相邻两段共用。正式时间与读取边界有微小时间差。
- results/live/parameters.csv 是所有实机全表快照。platform.csv、bench.json 保留设备树、恢复、监护和切换摘要。raw/com5.jsonl 保存飞控心跳、命令、回显与固件动作，raw/ram-observe.jsonl 保存静默边界与监护检查，raw/*.z 为板端 zlib 原件。原始日志中的主机时间以 UTC+8 记录，板端未校时，绝对日期不可混用。
- results/live/c2k.json 为独立域 93、私有网络和共享内存环境执行既有 c2k_replay 的结果。reference/source_time_guard.hpp 是原始守护。带 --cpp 的核查用该头文件逐帧重放，并核对离线回放器已记录的结果。再次运行原 ROS 二进制还需原工作区和运行时，本包不附第三方运行环境。
- results/replay.json、results/replay.csv、results/segments.csv 与 reference/input.json 对应设计报告中的上轮输入。results/live/conditional.csv 与 conditional-trace.csv 对应本轮输入上的假设回放，未纳入验收。均没有重造前 500 次快同步或补齐窗间帧。主判分只使用本轮接收到的实测值。
- checks/ 保存测试及构建记录。个别日志保留了被纠正的夹具、旧环形日志误判等过程。实际速率交叉核对见 raw/client-high-verified.json、raw/client-low-verified.json 和 results/high.json。飞控初始化直接输出、进程持有者、业务载荷、串口时钟和持久参数共同确认速率。系统服务描述中的 921600 为静态名称。
- reference/design.html 为用户提供的原设计。reference/*NEXT.md 和 previous 下的历史操作记录仅作来源审计，其历史外链及授权均不延续到本轮。host 与 ops 中的现场程序已按纯文本归档。不要运行历史台架操作。
- release 中是经过本轮验证的隔离候选，限台架分析。唯一原版以设计报告指明的 12 月 16 日发行件和 SHA-256 为准。未授权下一次刷写、接入动力、持久化或飞行。设备及端口标识仅供本机审计，请勿向外转发未脱敏的原始记录。
