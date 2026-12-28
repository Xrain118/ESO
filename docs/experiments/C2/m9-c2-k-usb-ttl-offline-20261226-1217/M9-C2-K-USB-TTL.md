# M9-C2-K　USB 转 TTL 离线评估

**先保留 COM9，暂不接入飞控。** 现有唯一一只 CH340 用于鲁班猫调试。候选业务链路还缺独立适配器、V6X 底板修订和 TELEM2 线束证据。上轮四次软重启额度已用完。按原操作单停止 UART0 DMA，后续硬件试验需新授权。

主机侧完成了归档核验、A/B 采集配置、复位溯源回放和两项限频候选验证。本次没有打开 COM5 或 COM9，没有换线、通断电、重启、操作板端服务、构建 PX4 或刷写固件。硬件回环和硬件对照的实测次数均为 **0**。[下一步操作单](NEXT.html) · [复算说明](README.html) · [结果摘要](results/summary.json)

## 1　先把上轮结论固定下来

[上轮压缩包](reference/previous/ESO-M9-C2-K-UART0-DMA-1500-STEADY-20261226-1044.zip)的[外部 SHA-256](reference/previous/ESO-M9-C2-K-UART0-DMA-1500-STEADY-20261226-1044.zip.sha256)、ZIP 完整性及内部 405 项校验全部通过。上轮复算器重建的 62 份结果逐字节一致，34 个反例按预期被拒绝。此次另用[原版 C2-J 时钟判断](reference/source_time_guard.hpp)复核 3,938 个回调状态，包含历史窗口和带发现期的重叠回放，不能当作独立样本总数。[核验记录](checks/prior.txt) · [基线摘要](results/baseline.json)

| 历史对照项 | 下次需要重新核实的内容 |
|---|---|
| 飞控与客户端 | [CUAV_FMU_V6X](reference/previous/ver-all.txt)，FMUM `0x001`、BASE `0x002`，PX4 v1.18.0，12 月 16 日构建。恢复记录中[客户端](reference/previous/client-boot.txt)回到 `/dev/ttyS4`、921600 |
| 参数 | [1,830 项参数](results/parameters.csv)全量逐项比较。重点有 `UXRCE_DDS_CFG=102`、`SER_TEL2_BAUD=921600`、`UXRCE_DDS_FLCTRL=0`、`UXRCE_DDS_SYNCT=1`、`UXRCE_DDS_DOM_ID=95`、`SYS_HITL=0`、`SYS_AUTOSTART=4001`、`CBRK_IO_SAFETY=22027` |
| 鲁班猫 | [17 项原件](results/originals.csv)、[运行设备树](reference/previous/fdt.json)和[恢复状态](reference/previous/restored.json)分开核对。归一化设备树摘要以 `9cfdd9e2` 开头，UART0 已无 `dma-names`。恢复后曾在测窗外看到 `oe` 从 2 到 3，不能归入长测或未来 A 窗 |
| 隔离 | 上一轮为上锁、非 HIL、无 Offboard、无 failsafe，ESO Mode 0、零输出和零写端。输入无效，`validity_flags=206`，常见故障 34 涉及本地位置与分配器状态。以上仅作历史基线，不能代替重新检查 |

### 失信原因需要逐条看残差

12 月 26 日的 1,500,000 波特 DMA 长测持续 1,800 秒，1,795 个正式样本中有 14 个 RTT ≥6 ms，最大 7.691 ms，达到 10 ms 的为 0。绝对残差 >5 ms 共 11 次，建信后失信 11 次，之后均重新建信。**其中 8 次失信的 RTT 低于 6 ms。** 只复核慢包会漏掉大部分失信。

[首次失信](results/archive-losses.csv)发生在第 179 个样本，距首次观察到收敛 207.335413 秒，距长测开始 179.407978 秒。RTT 为 6.819 ms，观测偏移减估计偏移为 −5.805 ms。窗内串口错误增量为零也不能证明对时可靠。继续保留原判据，6 ms 为复核线，10 ms 为 RTT 拒绝线，残差边界严格为绝对值大于 5 ms。[分窗统计](results/archive-clock.csv) · [逐条复核](results/archive-reviews.csv) · [首次触发与缺项](results/archive-events.json)

## 2　独立适配器的筛选与限制

[Windows 只读设备清单](checks/host-ports.json)列出 CH340 对应的 COM9 和飞控 COM5。用户确认只有该只 CH340。Windows 端口号不能推断鲁班猫 Linux 节点，也不能证明模块 TX 逻辑电平。业务链路需要鲁班猫侧独立的 [USB Host 口](https://doc.embedfire.com/linux/rk3588/quick_start/en/latest/quick_start/lubancat/lubancat4.html)和另一只器件。

**建议优先核对 [FTDI TTL-232R-RPi](https://ftdichip.com/products/ttl-232r-rpi/)。** 选择理由是三线输出不带 VCC 引线，标称 3.3 V TTL，支持最高 3 Mbaud，且 Linux 驱动有部分错误计数维护路径。这里仅完成选型，未下单，也未确认实物电平裕量、驱动、线速或时延。[接口资料](https://ftdichip.com/Support/Documents/DataSheets/Cables/DS_TTL-232R_RPi.pdf#page=5)

| 事项 | 资料给出的边界 | 现场仍缺的证据 |
|---|---|---|
| 唯一身份 | [器件默认值](https://ftdichip.com/wp-content/uploads/2020/07/DS_TTL-232R_RPi.pdf#page=9)按 `0403:6001`、接口 00、`ftdi_sio` 筛选。相同 VID/PID 可对应多只器件 | 型号、唯一序列号、`by-id` 与 `by-path` 同指同一字符设备，核对设备号、USB 拓扑、接口驱动、内核与枚举代次 |
| 速率 | 目标为双向 921600、8N1、无软硬流控。按[上游 FT232R 分频](https://github.com/torvalds/linux/blob/v6.1/drivers/usb/serial/ftdi_sio.c#L1128-L1146)计算，八分之一分频单位约为 26，理论约 923,077 baud，偏差 +0.16% | 唯一持口进程回读真实配置。自身回环共用时钟，独立线速及与飞控的时钟容差仍需独立证据 |
| 缓冲与延时 | [FT232R 芯片资料](https://www.ftdichip.com/Support/Documents/DataSheets/ICs/DS_FT232R_V212.pdf#page=15)中 USB 到 UART 为 128 B，UART 到 USB 为 256 B。与 USB 包长、驱动请求块和应用缓冲分开记录。[厂商常见延时定时器](https://www.ftdichip.com/Support/Knowledgebase/settingacustomdefaultlaten.htm)为 16 ms | 核对 Full Speed、批量端点、`latency_timer`、节能设置和实测分布。16 ms 不能当作固定附加延时，不自行改低延时或 EEPROM |
| 驱动与计数 | [归档内核配置](checks/kernel-config.txt)来自 12 月 22 日 LubanCat 4 V1、6.1.84 aarch64，FTDI、CH341、CP210x 配置为模块 | 尚未确认现场模块文件、实际绑定、厂商内核实现和有效计数。缺读数时保留空值 |

[上游 Linux v6.1 FTDI 接收路径](https://github.com/torvalds/linux/blob/v6.1/drivers/usb/serial/ftdi_sio.c#L2389-L2416)按 USB 包状态维护 overrun、break、frame、parity 等信息，[驱动注册表](https://github.com/torvalds/linux/blob/v6.1/drivers/usb/serial/ftdi_sio.c#L2750-L2770)提供计数接口。不能推定与 UART0 的逐字节错误或缓冲溢出 `bo` 等价。同期 [CH341 驱动](https://github.com/torvalds/linux/blob/v6.1/drivers/usb/serial/ch341.c#L778-L798)没有登记相同的计数回调，[USB 串口核心](https://github.com/torvalds/linux/blob/v6.1/drivers/usb/serial/usb-serial.c#L570-L580)在缺失时可返回 `ENOTTY`。这些只说明需要验证什么，不能代替板厂内核的实际结果。

### TELEM2 核对范围

[PX4 v1.18 的 V6X 对照表](https://docs.px4.io/v1.18/en/flight_controller/cuav_pixhawk_v6x#serial-port-mapping)和[归档板级配置](reference/build/default.px4board)共同确认 TELEM2 对应 UART5、`/dev/ttyS4`。该节点在飞控侧，与鲁班猫的 `/dev/ttyS0` 或 USB 动态节点分属两台设备。参考[项目存档接口图](reference/build/pixhawk_v6x_pinouts.png)、[CUAV 手册第 6 页](https://manual.cuav.net/controller/Pixhawkv6x_manual_cn.pdf#page=6)及 [PX4 伴随计算机文档](https://docs.px4.io/v1.18/en/companion_computer/pixhawk_companion)。

| 图纸信号，按飞控视角 | 需核对的条件 |
|---|---|
| 1 为 +5 V | 供电脚单独绝缘，不经信号线束供电 |
| 2 为 TX 输出，3 为 RX 输入 | 核实插头视角、定位面、收发方向和逐芯通断，任一信号线只允许一端驱动，禁止双 TX 并接 |
| 4 为 CTS，5 为 RTS | 原配置不使用流控，两线各自隔离 |
| 6 为 GND | 核实参考地、电源域、USB 地回路、任一侧失电时的注入和反灌风险 |

**上述针号只供核图。** [FTDI 数据表第 6 页](https://ftdichip.com/wp-content/uploads/2020/07/DS_TTL-232R_RPi.pdf#page=6)在指定负载下给出 VOH 最低 2.2 V（3 mA）、VOL 最高 0.6 V（8 mA）。仍需将双向输出保证值与该底板接收门限、允许输入范围及掉电规格逐项比对。不能仅凭“3.3 V”、线色或历史 BASE ID 放行接线。缺项保留在[实物核对空表](profiles/bench-unfilled.json)。

## 3　两路采集怎样保持可比

[共同配置](profiles/common.json)固定原固件、话题、921600、域 95、仅本机和原 Agent 2.4.3。两路统一新增安全事件订阅，便于复位归因。相对上轮旧采集器，订阅负载已经变化，旧数据只作历史参考。两路配置均禁止硬件启动。

| 检查 | [A 原版中断](profiles/A.json) | [B 独立 USB](profiles/B.json) |
|---|---|---|
| 选口与绑定 | `/dev/ttyS0`、16550A、MMIO `0xFD890000`、IRQ 36，核对原服务和设备树 | 依据独立实物和[离线快照解析器](offline/usb_identity.py)确定完整别名、设备号及驱动。`observed_binding` 尚为空，不沿用 ttyS0、IRQ 36 或 DMA 断言 |
| 边界证据 | 记录 [serial_core](https://github.com/torvalds/linux/blob/v6.1/drivers/tty/serial/serial_core.c#L1880-L1898) 串口行与各核中断，强制 TX、RX、IRQ 推进，错误项 `oe/fe/pe/brk/bo` 不增长、不回退 | 记录实际身份和枚举连续性。业务期间尚无获证的非侵入计数来源，所有字节与错误字段为 `null`。不能用 A 路的省略零值规则 |
| 独占与异常 | 核对原件、二进制、进程启动时刻、服务实例、唯一 FD、锁设备号和 inode | 同一独占锁，同等持口检查。监视设备变动、事件溢出与重枚举，即使 tty 名没变也要停止并保留未完成区间 |

[原服务定义](reference/c2i/eso-xrce-agent.service.txt)的 `BindsTo`、`After`、`ExecCondition`、三项端口预检、启动与启动后 FD 检查均绑定 ttyS0。只改 `ExecStart` 仍然依赖旧设备，[systemd 的普通补充配置](https://www.freedesktop.org/software/systemd/man/latest/systemd.unit.html)也不能删除既有依赖。未来如获准，B 需另审仅运行期存在的独立服务，保持原程序、参数、隔离和 `/run/eso-xrce-agent/owner.lock`，禁止断线自动续窗。没有创建、安装或修改任何服务。

**计数原则。** 单独台架可由唯一持口进程核验 `TIOCGICOUNT` 和 termios。Agent 持有业务口时不另开串口、不复制 FD、也不通过 `stty` 查询。未证明计数可比性前，B 只能报告可观察的对时、连续性和异常，不能据此判定串口零错误。[持口和边界检查](offline/serial_evidence.py)

### 同一采集负载

| 数据流 | 记录约束 |
|---|---|
| `/fmu/out/timesync_status` | 仅 DDS 协议 2。保存入回调单调时刻、墙钟、双时间戳、观测偏移、估计偏移和 RTT，超时 2.5 s |
| `/fmu/out/vehicle_status_v4` | 监看上锁、模式与意图、HIL、failsafe 和 Offboard 接收状态，超时 1.5 s |
| `/eso/pregme/status` | Mode 0、输出、输入有效性、故障、复位计数、`reset_reason_flags`，超时 300 ms |
| `/eso/pregme/safety_event` | 事件序号、来源、采样时间、复位计数、当次原因和故障。可靠、易失、深度 10，无周期事件要求，前三路使用传感器 QoS |

[回调和消息类型核验](offline/codec.py)核对[四种定义及构建摘要](checks/source-matches.csv)。[离线采集器](offline/capture.py)只处理归档或合成的监护证据，未提供面向实机的启动入口。采集前仍需检查现场的程序、类型支持和实时发布关系，主机侧定义一致不能替代这一步。

- **监护。** 核查唯一控制节点、四路发布端身份连续和 38 个 `/fmu/in/*` 输入零写端。目标监测周期 250 ms，长于规定间隔就拒绝该窗。独占 COM5，心跳年龄小于 2.25 s，监护状态年龄小于 400 ms。COM9 窗内零发送，采集数据只存[私有 tmpfs](offline/journal.py)。
- **时间。** 保留启动、发现和首次正载荷。以 COM5 首次观察到收敛为零点，用前后两组单调时钟配对记录不确定区间。先过 4 s 保护窗，再连续 600 s 或 1,800 s。相邻 30 s 只读一次共享边界，主回放不重置时钟判断，另列分阶段诊断。
- **中止。** 监护、设备、持口或可见错误计数异常时停止，封存未完成数据。不得把不完整段补齐。[合成示例](results/coverage-example.json)中 A 提前停止，B 起步晚 0.5 s，保护窗交集只有 3.5 s，长测交集只有 29.5 s。在线性映射、两路各 ±1 µs 的示例条件下，所有允许的对齐方式都覆盖的长测区间为 29.499998 s。整轮不能评为完整对照。[对齐方法](offline/compare.py)

## 4　复位标志能说明什么

**12 月 26 日第 26 段仍不能归因。** 旧记录只有 13 列，复位计数从 2 增到 3，故障从 34 变为 162，即增加 128 位。缺少该次原因和事件来源，无法判断是位置、速度、姿态或时间变化。不能用另一场试验的结果回填。[原始状态片段](reference/previous/eso-runs.csv) · [缺项记录](results/archive-events.json)

[板载 C2-I 源码](reference/c2i/pregme_control_node.cpp)中，[状态消息](reference/c2i/PregmeStatus.msg)保留最近原因，[安全事件](reference/c2i/SafetyEvent.msg)报告待处理原因和来源。按[位定义](reference/c2i/types.hpp)，1、2、4、8、16、32 分别表示水平位置、垂向位置、水平速度、垂向速度、姿态和 PX4 时间纪元。来源码 1、2、4 分别对应本地位置、姿态和飞控状态。来源描述上报路径，不能单独证明根因。

[新关联逻辑](offline/reset.py)按复位计数增量配对，允许状态和事件先后到达。序号跳变、计数跨越、原因不一致、来源冲突、组合来源不明、缺对或回调相隔超过 300 ms 均列为待核。300 ms 是本轮离线关联的保守检查值，与 C2-J 的对时阈值分开。首个事件之前是否漏报仍不可知。

### 用另一段真实历史数据验证关联

12 月 24 日的[独立归档](reference/gate/meta.txt)保留了完整二进制。离线反序列化 1,497 条 ESO 状态、59 条飞控状态、30 条对时及 2 条事件，另取 1,496 条已录制的本地位置计数用于交叉验证，没有为新 A/B 增加第五路订阅。

- 计数 14 → 15，事件 36 报告来源 1，原因 5，对应水平位置与水平速度。位置样本 850 的 XY 计数 16 → 17，VXY 17 → 18，Z 和 VZ 不变。`timestamp_sample` 与事件相同，回调相隔约 5.44 ms。
- 后续事件 37 的复位原因已归零，故障恢复为 34，状态仍保留 5。单看状态值会把旧原因当成本次事件。该窗另有第 28 条时钟拒绝，不能据此断言两者存在因果联系。

[历史校验](checks/gate.txt) · [CDR 解码器](offline/gate_cdr.py) · [配对结果与原始计数](results/gate-reset.json)

## 5　主机验证覆盖了哪些情况

| 离线验证 | 已得到的结果 | 无法据此判断 |
|---|---|---|
| [两路合成回放](results/simulations.json) | A、B 分别完成 600 s 和 1,800 s 的虚拟时间序列，共 160 个 30 s 段。每轮有 22 或 62 个边界，含保护窗和发现期记录 | 实机调度、监护时延、USB 稳定性和真实通过率 |
| [异常与边界测试](results/controls.csv) | 227 项均符合预期，209 项拒绝，18 项标记复核。覆盖争口、锁、重枚举、图变化、信息陈旧、复位歧义、时钟阈值和提前停止等，13 项检查中止后的证据保留 | 现场是否具备全部观测手段 |
| [Linux 伪终端](checks/pty.json) | 新建虚拟端点，回读 B921600、8N1、无流控。序号、长度与 CRC 校验通过 37,500 × 1,024 B，另测 9 种短包各 200 次。检测挂断并拒绝旧句柄，新端点再过 100 包 | 未经过 USB、UART、电缆或飞控。38.4 MB 是测试字节量，不能折算为 600 秒通电。伪终端计数接口返回 ENOTTY |

[台架方案及待补字段](NEXT.html#s2)保留真实的持续吞吐、空闲与背景负载短包时延、断开恢复等要求。任何虚拟数据都不填入实物空表。

## 6　缺少独立适配器时的降载备选

**优先级由历史流量排序。** 飞控到 Agent 方向，921600、8N1 的名义上限是 92,160 B/s。按[149 次有效载荷读数](reference/traffic/measurements.csv)和[三个前向字节计数窗](reference/traffic/counters.csv)复算，原条件约 63,791 B/s。两项都限频时估计约 52,266 B/s，减少约 11.53 kB/s，名义占用下降 **12.51 个百分点**。其中主要贡献来自里程计。实际 USB 和实际限频效果均未知。

| 离线方案 | 里程计上限 | 三点设定值上限 | 估算前向 B/s | 名义占用 |
|---|---|---|---|---|
| 历史基准 | 100 Hz | 5 Hz | 63,791 | 69.22% |
| 仅限里程计 | 20 Hz | 5 Hz | 53,488 | 58.04% |
| 仅限三点设定值 | 100 Hz | 1 Hz | 62,623 | 67.95% |
| 两项同时限频 | 20 Hz | 1 Hz | 52,266 | 56.71% |

[四种方案原值](results/model.csv) · [逐话题算术](results/topics.csv) · [模型摘要](results/traffic.json) · [历史带宽报告复算](checks/history.txt)

**估算口径。** `vehicle_odometry` 每条载荷 114 B，减少 80 条/s，`position_setpoint_triplet` 每条 292 B，减少 4 条/s，直接合计 10,288 B/s。原实测载荷与逐话题名义相加相差 −53.89 B/s，所以历史模型相对实测基准的载荷差为 10,234.11 B/s。再计四字节对齐和每条平均约 13.46 B 的拟合开销，得到约 11,525 B/s 的线上差值。这些开销随拼包方式而变。

若同样长度的消息仍同时到达，原七条共 559 B 的串行占时约 6.07 ms，再加三条共 1,039 B 时约 11.27 ms。限频只能减少部分报文出现的次数，不能缩短同长度报文的串行时间。以上均不能换算成 RTT 或残差改善值。[原场景表](reference/previous/scenarios.csv)

### 已验证的改动范围

按 [PX4 v1.18 DDS 构建机制](https://docs.px4.io/v1.18/en/middleware/uxrce_dds)，在独立临时目录用[归档生成器](reference/build/generate_dds_topics.py)依次生成原表、候选表、恢复表。首尾与 12 月 16 日[原发布头文件](reference/build/dds_topics.h)逐字节相同。中间版本只把两项发布间隔从 10 改为 50 ms、从 200 改为 1,000 ms。生成代码按发送端订阅调用 `orb_set_interval`，这两个数是速率限制，不能保证实际发布频率。

36 个发布中其余 34 个、38 个接收全未改动。保留核心八路、对时、安全状态与 `sensor_combined`。`vehicle_local_position_setpoint` 与三点设定值不同，保留原样。入向的视觉与动捕里程计同样不变。[配置差异](candidate/limits.diff) · [生成差异](candidate/intervals.diff) · [74 项接口对照](candidate/interfaces.csv) · [生成结果](results/candidate.json)

### 已经找到真实依赖

| 范围 | 核对结论与限制 |
|---|---|
| 运行节点与控制 | [C2-I 历史图](reference/c2i/ros-end.json)的 9 路订阅未含这两项。[指定目录 254 个文件](checks/scan.csv)未见目标话题或类型直接引用。不能排除现场动态订阅、重映射或外部节点 |
| 录制与分析 | 逐项检查 [5 个 rosbag 相关脚本](checks/recording-review.txt)的固定列表、循环、条件项、读过滤和等待条件，未见这两项。标准 K 录制和上轮长测也未直接订阅 |
| 扩展诊断 | [A/B/A](reference/b10/aba_record.cpp) 和 [B10](reference/b10/c2k_record.cpp) 扩展记录器在第 58、59 行订阅两项。[测试数据](reference/b10/c2k_fixture.py)、[相位复盘](reference/b10/phase_review.py)与[中止分析](reference/b10/partial_analysis.py)使用相关通道。新限制会改变样本数量、间隔与成组关系，旧窗口判据不可直接套用 |
| 历史实证 | [B10 二进制复核](results/b10.csv)有里程计 186 条、三点设定值 9 条、IMU 377 条。该窗是 1,500,000 波特且因 `oe` 增长提前中止，只证明录制依赖，未用于拟合 921600 的模型 |

[消费者明细](results/named-consumers.csv) · [覆盖范围与缺口](results/dependencies.json) · [扩展记录归档校验](checks/b10.txt)

### 回退基准只认归档发行件

主机上[原始固件清单](reference/build/firmware.json)与[本地校验](checks/images.json)相符。12 月 16 日归档发行件与当次构建产物完全相同，板号 7001，解压镜像 1,954,848 B。记录的原文件路径和 SHA-256 如下。

```text
/home/ubuntu/px4-hil-artifacts/m9-c1-dds-build-20261216/release/cuav_fmu-v6x-v1.18.0-c1-dds-hil-20261216.px4
a76d93f06bc57a3b648df7aa7301a794bc2c9eec1f694ad163e9eaa823c108a4
```

**避免误用 12 月 13 日的本地构建。** 即使版本号和 DDS 头文件一致，本地另一个镜像只有 1,954,744 B，摘要也不同。本轮没有读回飞控闪存，复算包未另附可刷写的候选镜像。改变固件、构建或话题前仍需单独授权。

## 7　当前决策

保持原接线和 921600，COM9 继续用于调试。先核对独立器件、底板和线束资料。完成独立回环并另获硬件授权后，才具备评审双路对照的条件。若继续评估降载，先核对现场所有订阅和扩展录制的采样要求，保持原链路，不把换线和限频叠加在同一次试验里。

[下一步操作单](NEXT.html) · [复算和验证](README.html) · [封存清单](SHA256SUMS.txt)
