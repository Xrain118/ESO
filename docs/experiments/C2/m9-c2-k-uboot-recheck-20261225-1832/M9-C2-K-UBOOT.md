# M9-C2-K　鲁班猫 4 引导复测与恢复核验

**可以暂停 U-Boot，具备只在 RAM 中准备 Linux 工作树所需的命令和地址空间。** 本次在真实板上进入 `=>`，核对 99 个命令入口和原启动链，执行一次 `boot` 后原样进入 Ubuntu。建议下轮仅在 **921600** 试验 UART0 的 `dma-names`。本轮没有试写工作树，DMA 实际搬运、试启后的回退与 1.5 Mbaud 稳定性仍待验证。

[下一轮最小操作单](NEXT.md) · [原始串口记录](raw/com9.rx.bin) · [引导时间线](results/derived/stages.csv) · [逐条回显](results/derived/read-answers.txt) · [离线复算说明](README.md)

> 2026-12-25，主机时间 UTC+8。只对鲁班猫 4 发出一次正常软重启命令。飞控全程独立供电，COM5 持续监护。没有执行手工写盘、保存环境、安装插件、改服务、改速或 PX4 准备。已释放两口。恢复检查发现一次新接收溢出，故障 34 仍在。本轮不作通信质量验收。

## 1　上一轮证据为何不足

复核了 16:23 归档和 15:56 主机合成归档。[归档核验](checks/previous.txt)中前一包的 SHA-256 为 `1526e29dfbff86ba97a04bc44f0c2256232a41ca2c54eb0156cb4f8fbb2369be`。上次抓取的 [97 B](reference/reboot-old-97.bin) 与本次连续流的前 97 B 完全相同。旧 Linux 提示符在第 69 字节结束，随后还有终端控制序列。**把旧提示符当作重启完成造成了截断。** 撤回据此转向里程计 20 Hz 的建议。双话题移除评估条件也没有触发。

重启前用真实 97 B 的全部 98 个前缀、分段引导标识、两种换行、自动继续以及查询器失败场景做了[离线测试](checks/tests-live.txt)。接收线程先于重启命令开始，独立于查询器。新登录页完整判定依次要求主 U-Boot、内核、新 Ubuntu 横幅和登录提示符，随后留出静默时间。本次走完整分支。事后按真实到达顺序回放登录提示符之前的 **3,090 个接收块末端**，即使模拟每处长时间静默，也没有一处满足结束条件。[启动前代码摘要](checks/checked-code.json)与[请求时摘要](raw/reboot-issued.json)一致。

## 2　一次重启的原始证据

| 主机时刻 | 首字节偏移 | 实测事件 |
|---|---:|---|
| 18:42:12.070 | 0 | COM9 单接收线程就绪，1500000、8N1、无流控，仅用于调试台 |
| 18:42:12.185 | 0 | 发送一次 `sudo -n /usr/bin/systemctl reboot`，旧 shell 随即回显 |
| 18:42:13.408 | 97 | 旧系统关机日志开始，含 watchdog 和内核告警 |
| 18:42:14.646 | 61229 | DDR 初始化，随后 SPL、BL31 |
| 18:42:15.101 | 64503 | 主 U-Boot 标识出现 |
| 18:42:15.245 | 65561 | 接收倒计时提示，显示 Ctrl+C、2 → 0，进入 `=>` |
| 18:42:15.493 | 65658 | 首条只读查询开始，随后保留了全部 53 条问答 |
| 18:46:29.388 | 84890 | 已核对默认链，发一次 `boot`，回显于 29.389 |
| 18:46:29.420 | 85024 | 真正发现 `/boot.scr` |
| 18:46:29.964 | 86850 | `Starting kernel ...` |
| 18:46:47.461 | 91603 | Ubuntu 22.04.5 LTS 新横幅，47.463 出现登录提示符 |
| 18:46:48.534 | 91658 | 接收完成，关闭 COM9，交还现场登录 |

总计 **91,658 B / 3,091 个主机接收块**。增量偏移连续，内存接收与落盘逐字节相同。SHA-256 为 `1aef36e6996eb0b76c82ec9347254ab9beb532f50d80e842127e4b7dac0d1b97`。这是接收端完整性证据，不能保证物理线上每字节均无误。主机从发 `boot` 到新横幅约 18.073 s，整段包含约 254 s 暂停核查，不能用来推算正常冷启动用时。

**按键时点。** 两组各 3 个 Ctrl+C 在主 U-Boot 标识之后、倒计时文字到达主机之前发出。串口记录为 18:42:15.119 和 15.148，随后见倒计时结束及三条多余的 `<INTERRUPT>`。没有在旧 Linux、SPL 或内核发送暂停键。下次应在实测提示出现后先发单个 Ctrl+C，看到提示符立即停止按键。[主程序输出](results/derived/loader.txt) · [全部发送事件](results/derived/tx.csv)

### 记录中的三个例外

1. 第 4 条长 `printenv` 的回显将 `bootcmd_mmc0` 显示为 `bootcmd_mm0`。原查询器停止，接收线程保持运行。补查复用同一 COM9 设备对象的只写句柄，没有再开读口。在间隔约 2.5 ms/字节的 49 条较短命令中，49 条均与回显一致，包含对该变量的独立复查。53 条合计 52 条完全一致。未判定差异源于哪一端。原进程记录 8 条发送事件，加上补查 49 条，共 57 条。[补查日志](raw/supplement.jsonl) · [逐条比较](results/derived/read-queries.csv) · [句柄语义](https://learn.microsoft.com/en-us/windows/win32/api/handleapi/nf-handleapi-duplicatehandle)
2. 18:43:35.464 COM9 侧读取主机共享监护状态文件时遇到一次 `PermissionError(13)`，原记录保留 `com5_alarm=true`。当时自动查询已暂停。独立 COM5 在 35.456 收到正常心跳，前后每秒均有记录。补查前和逐条发送前重新检查监护状态。下次在状态文件不可读时停止发令，独立接收继续，复核新鲜心跳后才可恢复。[状态交叉验证](results/derived/safety.json)
3. 18:45:48.828 的中间标记 `observed boot-path` 被环境变量中显示的脚本字符串触发。它没有触发结束。复算把真正的启动识别限定在 `boot` 发送之后，要求实际路径、连续读数、内核与新登录页。时间表以原始字节及发送位置为准。[交叉检查](results/derived/cross-check.json)

## 3　引导器和启动介质

主程序报告 `U-Boot 2017.09`，构建于 2026-07-02 02:56:42 UTC，板型 `lubancat-4`，内存 8 GiB，提示使用默认环境。`bootdelay=2`，`bootcmd` 已重复核对。下行是变量值，仅用于说明，不能整行粘贴执行。

```text
run distro_bootcmd;boot_android ${devtype} ${devnum};boot_fit;bootrkp;
```

- SPL 先试 MMC2 无卡，再试 MMC1，读取扇区 `0x4000` 的 FIT，进入 BL31 并转到主程序。SPL 编号和 U-Boot 命令编号分开记录。
- 主程序 `Bootdev(atags)` 为 `mmc 0`。`mmc list/info/part`、`fatls mmc 0:1 /` 和 Linux 挂载相互印证。`mmc@fe2e0000` 为 58.7 GiB eMMC，MMC 5.1、HS200、8 位，分区表 EFI/GPT。P1 为 LBA `0x8000–0x107fff`，512 MiB VFAT 对应 `/boot/firmware`。P2 对应 ext4 根文件系统。`mmc@fe2c0000` 为设备 1，现场无 TF 卡。
- `distro_bootcmd` 搜索顺序为 `mmc1 mmc0 mtd2 mtd1 mtd0 usb0 pxe dhcp`。优先可启动分区，无列表时用 1。依次查 `/`、`/boot/`，各前缀先查 extlinux，后查 `boot.scr.uimg`、`boot.scr`。本次命中 `mmc 0:1 /boot.scr` 后启动成功。Android、FIT 等后续分支未执行。
- 只读核查后，未改环境的空提示符直接执行 `boot` 已实测恢复。其语义与现场 `help boot` 和 [U-Boot 默认启动说明](https://docs.u-boot.org/en/latest/usage/cmd/bootd.html)相符。这个结果不覆盖下轮已导入临时环境或树损坏时的回退。

[实际变量](results/derived/observed-env.json) · [现场帮助和介质问答](results/derived/read-answers.txt) · [原样启动全文](results/derived/original-boot.txt)

### 实测支持的命令

| 用途 | 现场能力和边界 |
|---|---|
| 设备树 | `fdt addr`、`header`、`print`、`get size`、`get addr`、`resize`、`apply` 和 `set` 均见帮助。仅执行无地址的工作树、控制树查询。 |
| 文件与 RAM | 列有 `load`、`fatload`、`ext4load`、`md`、`mw`、`mm`、`nm`、`cp`、`crc32`。未见 `loadb/loadx/loady/loads`。下一轮可直接使用原文件和工作树命令，无需上传第四个插件。 |
| 启动与边界 | `env import`、`setenv`、`run`、`source`、`booti`、`boot`、`bdinfo`、`bidram_dump`、`sysmem_dump` 可用。`saveenv` 等持久化命令未执行。 |

[完整 99 项](results/derived/commands.txt)。帮助中的名字证明接口存在。原路径已实际加载文件、叠加三项并引导 Linux。单独的 `fdt set`、手工装载及试启没有在本轮执行。

## 4　原启动链与可用内存

`boot.scr` 先从启动分区读取 `ubuntuEnv.txt`，导入后才确定真实树名。提示符处默认的 `rockchip/rk3588s-lubancat-4.dtb` 没有用于本次最终启动。实际使用 **rk3588s-lubancat-4-v1.dtb**。导入后追加一次 `root=LABEL=writable`，工作树扩容 `0x10000`，再依次加载原三个插件、内核和 initrd。[boot.cmd 原文](reference/boot-script-readonly.txt)摘要匹配原机文件，执行次序由 [COM9 实录](results/derived/original-boot.txt)确认。没有把脚本文本当作二进制 `boot.scr` 的独立反编译结果。

| 顺序 | 文件或对象 | 实读字节 | 地址 |
|---|---|---:|---|
| 1 | `/boot.scr` | 1,677 | `0x00500000` |
| 2 | `/ubuntuEnv.txt` | 4,442 | `0x07000000` |
| 3 | `rk3588s-lubancat-4-v1.dtb` | 265,950 | `0x08300000` |
| 4 | `rk3588s-lubancat-dp0-in-vp1-overlay.dtbo` | 805 | `0x08200000` |
| 5 | `rk3588s-lubancat-4-hdmi0-overlay.dtbo` | 1,585 | `0x08200000` |
| 6 | `rk3588-lubancat-uart0-m2-overlay.dtbo` | 345 | `0x08200000` |
| 7 | `/vmlinuz` | 41,165,312 | `0x00400000` |
| 8 | `/initrd.img` | 19,371,678 | `0x0a200000` |

**工作树与控制树必须分开。** `fdt addr -c` 只查询，得到 `0xeb9f9918`，与 `bdinfo` 和重定位日志相符。执行原脚本前，裸 `fdt addr` 未返回有效工作树地址。工作树要由文件加载后明确选择。此次实测 Linux 使用 `0x08300000` 原位工作树，绝不能将控制树指针用作工作树地址。[U-Boot 两类 FDT 的定义](https://docs.u-boot.org/en/latest/usage/cmd/fdt.html)

下表按 **左闭右开** 列出范围。地址来自本机环境、`boot.cmd`、现场帮助、启动输出和 Linux `/chosen`。装入大小按文件长度复算，保留范围按日志取较大边界。

| 内存范围 | 用途 | 操作限制 |
|---|---|---|
| `[0, 0x00200000)` | ATF 和 SHM | 不触碰。低地址 DRAM 可用段从 `0x00200000` 起。 |
| `[0x00400000, 0x02b42200)` | 内核文件装入范围 | 后续运行期范围可能更大。`0x00500000` 脚本地址和 `0x00600000` PXE 地址都落在其中，按阶段复用。不得在此寄存仍需执行的自制脚本。 |
| `[0x07000000, 0x0700115a)` | 环境文件 | 导入前校验长度和校验值，仅改易失环境。 |
| `[0x08200000, 0x08200631)` | 三个原插件共用的装入区 | 一次只装一项，校验和叠加成功再复用。 |
| `[0x08300000, 0x08354000)` | 传给 Linux 的树及交接预留 | 日志先显示 `size=0x51000`，最终原位末地址 `0x08353fff`。整段按占用处理。 |
| `[0x0a200000, 0x0b47969e)` | initrd | 长度 `0x127969e`，与 Linux `/chosen/linux,initrd-start/end` 一致。 |
| `[0xeb7f9900, 0xeb9f9900)` | 栈 | 保留。 |
| `[0xeb9f9900, 0xf0000000)` | U-Boot 和控制树 | 重定位地址 `0xedc1e000`，控制树 `[0xeb9f9918, 0xeb9fecd8)`，均不得改写。 |

上述核对只覆盖原方案要同时存活的缓冲区。`kernel_addr_c=0x05480000` 和其余未列地址不能据此推断为空闲。真实下轮必须重查现场内存表。[文件地址、摘要及 CRC32](results/derived/file-extents.csv) · [范围复算](results/derived/memory.csv)

**只加一项的容量估算。** 重新只读解析前次主机的原三插件基准副本，共 1,509 节点、8,077 属性，紧凑大小 265,959 B。`serial0`、`uart0` 均指向 `/serial@fd890000`。原 `pinctrl-0=0x417` 指向 `/pinctrl/uart0/uart0m2-xfer`，`dmas=<0x9c 6 0x9c 7>`。字符串表已有属性名，新增属性头 12 B，两个带终止符的字符串占 6 B，对齐后 8 B，预计共增 **20 B**。按原日志 `0x51000` 比较，紧凑模型还差 65,797 B 才触及该边界。这是容量估计，实际工作树仍需现场 `fdt header` 和节点读回。[原三项复算](results/derived/three-originals.json) · [此前主机单属性差异](reference/uart0-only.diff)

## 5　Linux 与飞控恢复

| 项目 | 恢复证据 |
|---|---|
| 启动身份 | 旧 `5113b9c1-d67e-4fc2-9913-6fbe93135fb0`，新 `8e7f2f64-c073-4138-ab41-a4cf47d9b85e`。用户说明归档后的上电属于现场准备，前 5 次、后 3 次读取在各自系统内一致。端口映射与前次相同。 |
| 文件 | 原三插件、基础 DTB、脚本、环境、内核、initrd、服务与进程等共 **17 组**摘要逐项相同。另查恢复后 `/sys/firmware/fdt`，270,464 B，SHA-256 `467d3a22206b85779a8527fe090fc45dedc9b5f8ba275dd72beee3747568cff1`，与历史原版一致。 |
| Linux 与 UART0 | Embedfire LubanCat-4 V1，`6.1.84 aarch64`。节点 `okay`，仍缺 `dma-names`。新启动串口日志出现缺名信息，同一内核时标的日志显示 DMA 请求失败、使用中断。`dma0chan6/7` 的 `in_use` 都为 0。 |
| TELEM2 | 飞控 `SER_TEL2_BAUD=921600`，Agent 2.4.3 实际命令行为 `-b 921600 -v 3`。`uartclk=14745584`，`sclk_uart0=14745599` Hz，与原速吻合。探测时 `base_baud=1500000` 和调试台的 1500000 均不能代表这条业务链的速率。 |
| Agent 持口 | 原 PID 1043，恢复后 PID **1041**。系统级 `fuser -v` 两次仅见该进程，服务 active、enabled，`NRestarts=0`，无波特率覆盖。仅 Agent 读 `/dev/ttyS0`。 |
| 飞控 | CUAV FMU V6X，PX4 1.18.0，`935addf1d6be`。上锁、未预解锁、非 HIL、未进 Offboard，`CBRK_IO_SAFETY=22027`。COM5 从 18:41:53.452 至 18:48:02.458 收到 370 次心跳，最大间隔 1,002.384 ms。 |
| 会话与对时 | 启动前后均见串口 XRCE 已连接。恢复后 18:47:35.560 读到 `timesync converged: true`，飞控报告 Payload tx 52,263 B/s。未测首次收敛用时。 |
| ESO | v1.18，原 `v118.conf`，进程 1366 → 1352。`mode=0`、`enable_control_output=false`、`use_sim_time=false`。原配置保持。恢复快照可见 38 个 `/fmu/in/*` 话题，写端 0。**故障 34、mask 206、input_valid=false** 独立保留。 |

飞控 `actuator_armed` 时间戳加消息年龄的前后差为 342.004158 s，主机单调时钟差为 342.006992 s，结合连续心跳支持飞控未重启。XRCE 客户端累计最大循环间隔由 16.845601 s 增至 269.089395 s，覆盖了一次伴随板停机和暂停引导的时期。该计数不是对时 RTT，伴随板重启期间没有持续对时或持续 ROS 图可见性保证。写端、安全参数和会话状态按实际快照报告。

[飞控只读记录](raw/fc-watch.jsonl) · [逐心跳复算](results/derived/com5.csv) · [启动身份](results/derived/linux-identities.csv) · [17 项对比](results/derived/hashes.csv) · [恢复原始查询](raw/recovery-1.jsonl) · [恢复快照](results/recovery-1.json)

### 需跟踪的异常

| 主机时刻 | 启动身份 | TX / RX | oe |
|---|---|---|---:|
| 18:41:46.549 | 旧 | 62,907 / 28,456,795 | 2 |
| 18:42:11.962 | 旧 | 64,987 / 30,081,565 | 2 |
| 18:47:48.923 | 新 | 31,400 / 4,110,519 | 0，原行省略字段 |
| 18:47:55.324 | 新 | 31,942 / 4,519,828 | 1 |

**同一新启动内，6.401 s 两次状态读取之间新增一次接收溢出。** 期间 RX 增加 409,309、TX 增加 542。其余 `fe/pe/brk/bo` 字段均未见非零报告，未清计数，不跨 boot ID 作差。当时正在执行 COM9 恢复核对，不属于静默实验。不能归因为 COM9、DMA、改速或某一条指令，也不能从一次溢出推出确定的丢帧数。此次没有再次采窗或重启。与此前 1.5 Mbaud B10 静默窗 `oe 7→8` 各自保留。[计数原表](results/derived/uart-counters.csv) · [此前 B10 复核摘要](reference/summary.json)

- 旧内核关机有两条 `watchdog did not stop!`，在 `Restarting system` 后还有 CPU3 的 `tick-broadcast.c:737` 告警，后续见 trace 结束、DDR 和正常启动。未见 kernel panic。保留现场，不判定根因或用重启成功消除告警。
- SPL 后报告未提供 OP-TEE。主程序进入命令行前有缺失 misc、resource、初次取 DTB 失败等信息。后续已从 P1 实际读到 v1 树和三插件。内核还有显示、调试中断、PCIe 等提示，原文全部保留，未修改相关配置。[清理终端控制码后的全程文本](results/derived/console.txt)
- 板端日期为 12 月 23 日，主机为 12 月 25 日。`journalctl --list-boots` 尾部列出的 3 个 ID 都与本轮两次实际启动身份不符，`-b -1` 的停止日志不作为本次关机证据。当前内核日志用 COM9 相同的 `260.486415` 缺名事件交叉核对。时间线使用主机单调时钟和字节位置。
- [现场确认](on-site.txt)独立供电、无反灌、无桨、动力及执行器均物理断开。软件只能补充状态核查。没有发起写 eMMC、修改环境持久存储或启动文件的操作。原系统根分区按 `rw` 启动，常规关机、登录及系统日志可能产生系统自身写入。摘要一致不能证明整个 eMMC 物理零写入。

## 6　结论和下一步

**保留现有 PX4 和全部话题。** 已证实可以暂停、读取引导环境，并按原路径恢复。建议下一轮只在原树的 RAM 副本上补 `dma-names = "tx", "rx"`，使用原 921600 和自然业务，先核对运行树与通道归属，再核对实际 RX 进度。仅凭 `in_use=1` 或不再报错无法验收。若新启动继续增加错误、监护异常、服务失效或没有足够进度证据，停止推进并按授权恢复原版。

C2-J 仍保持协议 2、RTT 严格小于 10 ms、残差与估计阶跃各不超过 5 ms、双样本建信、至少 100 ms 进展、2.5 s 连续性、时间段隔离及八路年龄上限。状态 750 ms，分配器 250 ms，其余六路 200 ms。[保护实现存档](reference/source_time_guard.hpp.txt)只用于核对。本轮无对时诊断窗，没有上板 C2-J，没有 K1、K3 或闭环放行。

[下一轮最小步骤、验收条件、失败恢复和可复用提示词](NEXT.md)均未执行。当前授权的单次软重启已用完。
