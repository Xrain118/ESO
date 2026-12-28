# M9-C2-K　UART0 内存试启与原版恢复

**已停止。** 双端保持 921600。试启时 UART0 的 TX、RX 通道已分配，实际 DMA 搬运未证。鲁班猫已按原版启动，恢复验收仍有两项未通过。运行设备树原始摘要不同，UART0 接收溢出计数 `oe` 从 1 增至 2。COM9、COM5 均已释放，飞控未重启。请继续保持物理隔离。

2026 年 12 月 25 日 · 鲁班猫 4 V1 · Linux 6.1.84 · CUAV V6X · PX4 1.18.0　[复算说明](README.md) · [待证事项](NEXT.md) · [机器可读结论](results/derived/summary.json)

## 1　恢复到什么状态

本轮由主机发起的重启只有两次，均先告知现场，均只重启鲁班猫。第一轮进入内存工作树，第二轮自动走原 eMMC 默认路径。**一次试启和一次恢复授权均已用完。** 现场曾在预检期间另行重启鲁班猫，已单独记录并重新预检。

| 复核项目 | 预检 | RAM 试启 | 原版恢复 |
|---|---|---|---|
| Linux boot ID 前 8 位 | `db1e7997` | `2afd7643` | `494b6857` |
| UART0 `dma-names` | 缺失 | `"tx", "rx"` | 缺失 |
| 内核驱动 | 中断模式 | 取得 RX 与 TX 通道 | 中断模式 |
| DMAC0 请求 6 / 7 占用 | 0 / 0 | 1 / 1 | 0 / 0 |
| 单独持口的 Agent PID | 1034 | 1029 | 1035 |
| 系统级持口复核 | 6 次 | 5 次 | 3 次 |
| 17 项 SHA-256 | 全部相符 | 全部相符 | 全部相符 |
| 运行 FDT 原始 SHA-256 前 12 位 | `467d3a22206b` | `3e27d1e7a7e8` | `f9bb4d97cb1a` |

恢复时 COM9 记录到 `/boot.scr` 自动加载 v1 基础树，随后依次应用 DP0、HDMI0、UART0 M2。原环境、内核、initrd、树与插件、服务文件、配置、内核标识和运行程序等 [17 项摘要](results/derived/manifest.csv)逐项相符。串口日志和本次启动的内核日志都出现了 `8.229565` 的属性缺失提示，内核随后报告回退中断模式。两路请求均不再归属于 UART0。[恢复控制台](results/derived/return-console.txt) · [启动身份](results/derived/linux-ids.csv) · [唯一持口](results/derived/owners.csv)

**原始字节一致性未通过。** 恢复后首次读取 `/sys/firmware/fdt` 的摘要与历史原版不同，19:44:21.619 暂停。此后只核对原版恢复状态。独立的 `sha256sum` 复读仍为 `f9bb4d97cb1a…`。没有再次试启、修补设备树或覆盖配置。[首次读取](raw/linux-restored.jsonl) · [恢复复核](raw/recovery-only.jsonl)

三份 FDT 都是 270,464 B。[解析程序](offline/fdt_snapshot.py)单列 UART0 的 `dma-names`，对版本、兼容版本、启动 CPU、内存保留项、节点路径和其余属性原值排序后计算摘要。三次均为 1,510 个节点、8,083 个其余属性，摘要均为 `9cfdd9e26760…`。原版两次都没有该属性，试启时正好为 `74 78 00 72 78 00`。运行节点也给出相同结果。该比较不覆盖二进制布局、顺序和填充等差异。归档保存了[现场摘要和目标节点](results/derived/fdt.json)，未保存三份运行 FDT 全量字节，无法定位原始差异或认定成因。

## 2　为什么还不能确认实际搬运

**运行树与通道归属已确认。** `/serial@fd890000` 为 `okay`，M2 的 `pinctrl-0` 仍为 `0x417`，`dmas` 仍为 `<0x9c 6 0x9c 7>`。试启内核报告 `got rx and tx dma channels`。在 `fea10000.dma-controller` 上，`dma0chan6` 归 `fd890000.serial:tx`，`dma0chan7` 归 `fd890000.serial:rx`。当时物理线程分别为 3 和 2。逻辑请求号与线程分别核对。另有 I²S 占用同一控制器。[芯片方向](reference/rk3588-requests.json) · [内核、服务和通道原文](results/derived/service-kernel-dma.txt)

**自然业务在流动。** 同一 boot ID、同一个 Agent PID 1029 下，3 个只读状态点对应板端运行时间约 97.04–97.08、97.65–97.70、98.26–98.29 秒。表中为相邻点的差值。[状态点](results/derived/points.csv) · [增量](results/derived/increments.csv)

| 相邻点 | UART RX 字节 | Agent `rchar` | UART TX 字节 | DMAC0 IRQ 30 | ttyS0 IRQ 36 |
|---|---:|---:|---:|---:|---:|
| 1 → 2 | +39,359 | +38,526 | +83 | +5 | +100 |
| 2 → 3 | +38,616 | +38,616 | 0 | +4 | +93 |

**缺少可归属的传输进度。** 已有只读接口显示通道归属、占用和线程映射，未读到同一 RX 描述符的活动标识、位置或剩余量。两路 `bytes_transferred` 和 `memcpy_count` 在三个点均为 0。共享控制器中断不能归到请求 7，`rchar` 是进程级计数，各项也非原子读取。首段差值不能换算成丢字节数，次段数值相等也不能证明 DMA 搬运。TX 未取得可归属的完成记录。

[Linux DMAengine 客户端文档](https://docs.kernel.org/driver-api/dmaengine/client.html)区分申请通道、准备、提交与执行。厂商 [PL330 调试接口](https://github.com/LubanCat/kernel/blob/d841bee35630aca69cdc4d71089c82761bfeb023/drivers/dma/pl330.c#L3042-L3082)和 [8250 接收路径](https://github.com/LubanCat/kernel/blob/d841bee35630aca69cdc4d71089c82761bfeb023/drivers/tty/serial/8250/8250_dma.c#L175-L226)来自 [6.1.99 参考版本](reference/previous-vendor-source.json)。它们可解释线程映射和 FIFO 读数的局限，不能替代本机 6.1.84 的动态证据。没有打开追踪、挂载调试接口、访问裸内存、注入流量或另开业务口。

## 3　错误计数与最终停止点

| 同一次启动内 | 读数次数 | 首末间隔 | RX 增量 | TX 增量 | `oe` 首末值 |
|---|---:|---:|---:|---:|---|
| 新预检 | 5 | 146.900 s | +9,431,022 | +12,170 | 0 → 0 |
| RAM 试启 | 5 | 12.063 s | +771,162 | +999 | 0 → 0 |
| 原版恢复 | 2 | 54.982 s | +3,519,362 | +4,576 | **1 → 2** |

所有间隔使用主机单调时钟。每段只对同一启动内的首末读数相减。串口行未列出的错误项按 0 解析，`fe/pe/brk/bo` 均未见增量。没有清零。试启最后一次读取早于恢复重启，12.063 秒的结果仅覆盖所列复核间隔。三段时长与查询负载不同，不能据此评价改善幅度、丢样数或长期稳定性。[12 条原始计数行](results/derived/counters.csv) · [逐项计算](results/derived/counter-changes.json)

**19:44:18.249** 首读已有 `oe:1`。**19:45:13.231** 同一启动、同一 PID 读到 `oe:2`，确认新增一次。**19:45:13.235** 记录停止并释放 COM9。两条主机事件相隔约 3.8 ms，不能据此推断硬件溢出的发生时间。之后没有发送设备查询，COM5 被动监护至 19:45:27.082 关闭。原版恢复已执行，不再重启。[中止记录](results/derived/pauses.csv) · [监护收尾](ops/guard.out)

上轮原版恢复也曾在约 6.401 秒内观察到 [`oe` 从 0 增至 1](reference/uart-counters.csv)。两次复核都有自然业务和主机查询，均属非静默观察，分别记账。不能用上轮结果抵消或解释本轮新增错误。

## 4　如何确认只改了 RAM 工作树

先核验 [18:32 归档](reference/ESO-M9-C2-K-UBOOT-RECHECK-20261225-1832.zip)及其中的 NEXT 原件。上轮 103 项摘要、91,658 B COM9、370 条心跳和 19 个复算产物通过核对，保留一次长行回显差异及 18:43:35.464 监护状态文件读取失败。此次采用独立 COM5 进程和带随机询问值的即时应答，过期或失败时阻断发令。[前置核验回执](checks/prior.txt) · [监护测试](checks/test-guard.txt)

| 主机时刻 | 事件与证据 |
|---|---|
| 19:20:01 → 19:23:36 | 初始 ID `8e7f2f64` 与上轮一致。本机续验期间主机已释放 COM9，重接发现 ID 变化，立即停下。[现场确认只重启了鲁班猫](checks/reanchor.txt)后，以 `db1e7997` 重做预检。 |
| 19:33:08.738 | [通知试启](checks/notice-try.txt)后提交正常软重启。COM9 已开始连续接收。在主 U-Boot 横幅和倒计时出现后只发一个 Ctrl+C，19:33:11.283 出现空提示符。 |
| 19:33:26 → 19:39:23 | 按历史操作单逐行执行。7 次加载，5 次 CRC32，原 3 个插件依次应用。第 42 行为唯一设属性操作，第 54 行交接内核。[实发顺序与回显](results/derived/try-tx.csv) · [各行应答](results/derived/uboot-answers.txt) |
| 19:39:23.687 → 19:39:40.977 | 交接后不再输入，看到 Ubuntu 登录页。试启接收 20,554 B，2,746 块。[试启时间线](results/derived/try-stages.csv) · [控制台](results/derived/try-console.txt) |
| 19:42:50.693 → 19:43:13.131 | 搬运证据不足，[通知恢复](checks/notice-return.txt)后正常软重启。不拦截默认引导，自动到登录页。接收 11,386 B，827 块。[恢复时间线](results/derived/return-stages.csv) · [发送记录](results/derived/return-tx.csv) |

54 行均先核对原始回显再单发回车。试启记录中最小字符间隔为 4.6002 ms。试启提交回车或中断键时，引用的心跳最老为 987.7465 ms。控制树 `0xeb9f9918` 仅读取地址，Linux 工作树始终选用 `0x08300000`。扩容后为 `0x51000`。环境、v1、DP0、HDMI0、UART0 M2 的 CRC32 依次为 `4dae208f`、`99bda30f`、`635753c2`、`68510a23`、`ff581d3e`。[原件与地址](reference/file-extents.csv) · [U-Boot 两类设备树](https://docs.u-boot.org/en/latest/usage/cmd/fdt.html)

第 42 行只给 UART0 添加 `dma-names = "tx", "rx"`。回读为两个字符串，共 6 B。节点的其他打印行逐字相同，结构块由 `0x3bb48` 增至 `0x3bb5c`。加载 41,165,312 B 内核和 19,371,678 B initrd 后再次确认工作树及属性。按原地址及实测 initrd 长度[交接内核](https://docs.u-boot.org/en/latest/usage/cmd/booti.html)。没有保存环境、上传覆盖件或主动写 eMMC。按[现场边界](on-site.txt)，原 Linux 根分区以 `rw` 挂载，正常启动、登录、日志与关机可能产生系统自身写入。

## 5　飞控、业务与安全边界

- 现场确认飞控独立供电，无掉电或反灌风险，无桨，动力及执行器物理断开，原接线，无 TF 卡。`CBRK_IO_SAFETY=22027`，[PX4 参数说明](https://docs.px4.io/v1.18/en/advanced_config/parameter_reference#CBRK_IO_SAFETY)表明 IO 安全保护已旁路，须保持物理隔离。
- COM5 自 19:19:22.244 至 19:45:26.272 记录 1,565 条连续[心跳](results/derived/com5.csv)，最大间隔 1,003.402 ms。六组飞控检查间主机单调时间增加 1,492.784 s，飞控时间增加约 1,492.759 s，支持飞控全程未重启。版本 `935addf1d6be` 不变，上锁、未预解锁、非 HIL、无 Offboard，飞前检查未通过。[六组结果](results/derived/fc.csv)
- 飞控 TELEM2 和唯一 Agent 2.4.3 均为 921600。六次 XRCE 状态查询都显示串口已连接、对时收敛，恢复后发送载荷为 52,314 B/s。跨试启的累计最大循环间隔由 269.089395 s 变为 386.240325 s。该值不能当作 RTT。检查点无法保证鲁班猫重启期间会话连续。
- 三阶段 ESO v1.18 均为 Mode 0，控制输出关闭，控制向量为零。每次可见 38 个 `/fmu/in/*` 话题，写端为零。`input_valid=false`、`fault_flags=34`、`validity_flags=206` 保留。Agent 无覆盖项，ESO 保留 `v118.conf`，服务自动重启计数均为零。[服务和状态](results/derived/linux.csv)
- 未改固件、服务、波特率、话题或控制参数。只做状态核验，未采正式诊断窗。故障 34 独立保留。没有验证零丢样、RTT 改善或 C2-J 全部门限。未开展 K1、K3、上板 C2-J 或闭环。

## 6　其他异常及证据局限

预检时 Linux 长行在终端右边界多出空格和回车显示，主机未提交该行。完整重绘核实后按 Ctrl+C 取消。后续 10 次边界显示都经过全行重绘核对。该现象只涉及 Linux 编辑行。[取消记录](raw/linux-redraw.jsonl) · [Linux 查询索引](results/derived/linux-queries.csv)

预检还因 Fast DDS `udp_localhost` 重复注册错误暂停。比对[既有日志](reference/known-xml.txt)后确认预检和试启各在 ESO 启动前出现一次，后续各次过滤读取未增长。恢复后的过滤结果未见该行。保留问题，未改服务。两轮关机各见两条 watchdog 未停止提示，引导早期有 OP-TEE、DTB 等告警，两次均到达登录页，未见内核 panic。完整记录见[试启字节](raw/try.rx.bin)及[恢复字节](raw/return.rx.bin)。

时间均按主机 UTC+8 标注，差值优先用单调时钟。板端日历显示 12 月 23 日。RAM 试启的内核日志从约 372.686 秒起记，勿将通道申请行的 `377.989097` 直接当作 Linux 运行时间。用 boot ID、COM9、板端 uptime 和服务身份区分各次启动。试启和恢复后的本机登录及续验均在主机释放 COM9 后进行，归档不含登录密码。[离线复核与限制](README.md)
