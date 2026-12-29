# M9-E0 · 鲁班猫手动录包操作手册

目前仅有主机离线证据。以下板端步骤供后续授权的无桨维护窗使用。首飞当天清单只涉及记录，须在整机校准、无桨验收、飞控预检、T14、G6 和现场放行另行满足之后使用。没有任何一条录包命令会操作飞控或触发解锁。

## 一次性安装

1. 对照 [C2-K / M0 封板](../m9_c2_k_m0_seal.md)。账号 `cat`，Ubuntu 22.04、Humble、Micro XRCE-DDS Agent 2.4.3、TELEM2 ↔ UART0_M2、1500000 bit/s、DMA，ROS 域 95、仅本机、Fast DDS。[Agent 单元](../../src/eso_bringup/deploy/eso-xrce-agent.service)已同步封板版本，**921600** 仅用于历史记录。保留板上启用的 `eso-xrce-agent.service`、`eso-onboard.service` 及 v118 覆盖、C2-J 二进制、固件 13D198E5 和时间门限。禁止用仓库旧模板或新编译的控制程序替换它们。
2. 核对封板机的 `/opt/ros/humble/setup.bash`、`/home/cat/px4_ros2_ws_v118/install/local_setup.bash`、`/home/cat/ESO-onboard-v118/install/local_setup.bash`。所需包包括 rclpy、rosidl_runtime_py、rosbag2_py（SequentialWriter 支持 close）、rosbag2_storage_default_plugins、rmw_fastrtps_cpp、ament_index_python、Python 3.10、系统 NumPy、PyYAML、px4_msgs 和 eso_interfaces。另需 Ubuntu 的 bash、systemd、util-linux、sudo。缺包时先在维护窗补齐匹配的 Humble 版本，重新验收。无需板端安装主机绘图库、pyulog 或测试工具。
3. 在新目录放入审阅后的生产文件，保留可执行位。清单见 [files.txt](../../tools/flight_ops/files.txt)。正式机载分支从**包含 M9-E0 的已审核提交**经 [白名单流程](../branch_workflow.md) 导出，未提交修改不会进入 HEAD 导出。不得把本次候选目录覆盖到现有工作区。使用 Git 交付会记录提交、分支及修改状态，纯文件交付的 Git 信息可能为空，务必另存来源并核对 `revision.json` 中的逐文件摘要。
4. 在安装源核对 [配置](../../config/flight_recorder.json)。默认 `root=/home/cat/flight_data`，`aircraft_id=cuav-v6x-01`，保留 2 GiB，分卷约 256 MiB，队列 4096。机号按实物修改。目录须为 cat 可写、稳定挂载的本地介质。另换挂载点时，先确认挂载、调整模板 `RequiresMountsFor` 并重新验证，防止误写根分区。禁止改动 Mode 0、输出关闭、域和消息基线。
5. 确认现场 sudo 策略允许安装及手动启停这一个系统单元。日常脚本用 cat 执行，按需在启动和停止时输入 sudo 密码。安装程序不会改动 sudoers。

本轮未提交代码。可在主机从工作树重新生成录包专用候选包，目标目录必须不存在。包中仅有清单的 18 个文件和 revision.json，不含 ROS 运行时、控制程序、主机报告工具或数据。使用随包清单核对传输，来源须另行复核。

```bash
python3 -B -m tools.flight_ops.bundle output/m9-e0/新的候选包
```

使用已交付的候选包时，在授权维护窗内将压缩包与 SHA256SUMS.txt 一同放在新目录，先核对清单再解包，确认目录内原先没有 M9-E0 文件夹。

```bash
sha256sum -c SHA256SUMS.txt && mkdir review && tar -xzf M9-E0-recorder.tar.gz -C review
cd review/M9-E0
```

在候选工程根目录执行，先阅读预演结果。

```bash
python3 tools/flight_ops/install.py --dry-run
sudo /usr/bin/python3 -I tools/flight_ops/install.py --apply
cd /opt/eso-flight/current
python3 tools/flight_ops/install.py --board-check
systemctl --no-pager cat eso-flight-recorder.service
```

`--dry-run` 核对文件、Python 和 Bash 语法、配置及 systemd 模板。`--stage 临时目录` 可在主机普通用户下生成模拟根，不调用 systemctl。`--apply` 仅写独立版本目录、current 链接和新单元链接，执行 daemon-reload，不会启停或 enable 服务。安装日志的 previous 和 release 是回退依据。`--board-check` 在板端由 cat 执行，检查已安装清单、单元加载、原双服务状态、封板的两个单元与覆盖文件、只读参数和两份二进制摘要，并运行无 DDS 节点的环境与磁盘预检。摘要来自封板包 `results/post-final.json`。不一致时留存现场、查明差异，预检不会修复或降级环境。

## 每次记录的四个入口

在工程根或 `/opt/eso-flight/current` 运行，脚本都使用安装版。**一条 start 开始，一条 stop 结束**。无需让终端持续在线。

| 命令 | 核对要点 |
|---|---|
| `./flight_start.sh` | 拒绝重复启动。等待系统服务 READY 后显示新会话路径。Agent 或飞控延迟时允许 WAITING_FOR_DATA，不代表可飞。 |
| `./flight_status.sh` | 重新登录后查看 ActiveState、MainPID、会话、心跳、文件、频率、最新只读状态及告警。隔数秒复查已写条数持续增加。 |
| `./flight_stop.sh` | 保持供电。阻塞等待 SIGTERM、排空、关包、封存，再自动校验；未 active、退出异常或验收失败返回非零。 |
| `./flight_check.sh` | 停录后可反复核查最新存档，附绝对或相对会话路径可检查指定历史会话。检查原始哈希、文件、分卷、SQLite 结构、逐条 CDR 解码与索引、核心流及已知丢失。 |

系统级静态服务独立于 SSH、桌面登录、外部网络和飞控状态。录包器只订阅本机 ROS 消息，禁用标准输入，设备访问受限，降低 CPU 和 I/O 权重。系统服务、运维锁和数据根目录文件锁共同防重入。断流、解锁、上锁均不会结束记录。每次人工启动分配新 UUID，多次飞行可共用一段连续记录；如需按架次分包，须在地面安全状态确认本次停录完成后再启动。无自动停录尾窗、自动关机或开机自动录包。

## 无桨台架验收清单

全程无桨、上锁、动力和执行器物理断开。保留日志和结果，不向真实域注入合成数据。

- [ ] 固件、消息、服务摘要、模式、域、DMA 与串口唯一持有者均符合封板。记录双服务 PID、重启次数、时间保护、CPU、温度、可用空间和 UART 错误计数基线。
- [ ] 原双服务自动启动。未手动启动前录包器应为 inactive。完成 board-check。启动一次，再次启动应拒绝，首个会话、PID 不变。
- [ ] 验证 Agent 或飞控晚到、短时串口断流和恢复。仅在另行批准的通信中断试验条件下操作。不得增加 Agent 或串口读者。记录中断、重连与对时重建，掉线期间会话保持，恢复后原会话继续增长。
- [ ] 分别退出 SSH、关闭终端、切断外部 Wi-Fi。每次等待并重登，复查 PID、会话 ID、单调时间和持续写入。通信仍通时检查间隔内原始数据连续性。不要只看进程还在。
- [ ] 按预期最大时长留裕量持续采集，跨越分卷。对比录包前后双服务重启次数、时龄、CPU、内存、温度、磁盘速率、UART 错误、队列峰值和溢出。检查 graph、模式、故障与实时频率。发现写端异常、过载或时龄劣化时暂停验收。
- [ ] 在专用测试介质和隔离副本验证低空间、中断恢复及系统关停。禁止用填满板端系统盘或对真实实验硬断电来制造故障。测试 stop 后校验、导出、主机复核、中文报告，检查第二会话和历史原件未变。记录最长关包时间及校验时间。
- [ ] 逐项记录未满足项。文件通过不能替代输入有效、通信质量、估计器、飞控预检与整机安全验收。故障 34 分别核查位置位 2 和分配器位 32；保留其变化和原始无效样本。

## 当天软件清单

- [ ] 上电后确认原双服务和板端预检。记录机号、电池、载荷、天气、飞手、实际时区与板端钟差，预留原件及导出空间。
- [ ] 地面静止时执行 start，记下会话 ID，留足静止段。复查 status 的心跳、各核心业务流、写入增量、空间及只读观测。事件流可能没有新事件。缺流、异常写端、模式不符、预检或告警未澄清时不得以录包成功作为继续依据。
- [ ] 断开终端后服务继续记录。飞行控制全程由遥控器和 PX4 负责。发现记录故障不操作飞控、Agent 或 ESO。
- [ ] 落地、重新上锁并由现场负责人确认安全后，保留所需地面尾段，重登执行 status、stop、check。核对输出的会话 ID。停录过程中 SSH 中断时重新登录核实服务及指定会话。
- [ ] 确认服务 inactive、Result=success、校验完成并完成下述数据交接。按现场正常关机规程等待系统关机完成后才可断电，脚本不自动关机。失败时按下一节保全证据。

## 异常、升级与回退

```bash
cd /opt/eso-flight/current
./flight_status.sh
journalctl --no-pager -b -u eso-flight-recorder.service -n 100
systemctl --no-pager show eso-flight-recorder.service -p ActiveState,MainPID,Result
```

- 达到空间保留线、进程异常或写入失败会停止或留下不完整记录。服务 `Restart=no`，不把故障分段伪装成连续记录。先保全原件，排障后人工启动新会话。60 秒内最多启动 3 次。触发启动限流时先查原因，待限流窗口结束后再试。
- 正常停服的服务关包超时为 600 秒，逐条校验在服务退出后另计。超时、强制终止、介质故障或断电可能损失内存队列、写缓存、当前数据库尾部及索引，甚至损坏文件系统。不要假设损失严格限于某个秒数或一卷。发现未封存、WAL 残留或异常退出时停止写入原目录，连同日志与所有旁文件复制，按残缺证据处理。
- 回退须先确认录包器停止。使用 `sudo /usr/bin/python3 -I tools/flight_ops/install.py --apply --rollback 旧版本32位ID`，再重新 `cd /opt/eso-flight/current` 并执行 board-check。旧版本含当时的配置，核对机号和路径。首次安装无旧版时保持服务停止即可恢复原运行方式。需撤销单元注册时仅在确认目标链接指向本工具并停录后，由维护人员解除该单元链接并 daemon-reload。保留所有版本和数据。
- 升级前备份已安装版本、revision.json、单元链接指向与 journal 到独立介质。安装自动保留旧版，拒绝热更新和覆盖陌生同名单元。若目录切换后 daemon-reload 或校验失败，保留 previous 值并回退；不要通过修改封板服务解决。

## 导出、恢复与主机分析

停录后以 cat 执行。SESSION 使用 status 显示的完整会话路径。DEST 的父目录须已挂载、可写、在数据根目录之外，DEST 本身必须不存在。

```bash
cd /opt/eso-flight/current
SESSION='/home/cat/flight_data/cuav-v6x-01/实际会话ID'
DEST='/media/cat/外部介质/新的导出批次'
python3 tools/flight_ops/export.py "$SESSION" "$DEST"
```

工具取得共享锁，先核验原件，再复制和复核每个文件，生成 `DEST/EXPORT.json` 与 `DEST/会话ID/`。使用系统正常卸载流程。残缺原件在末尾显式加 `--incomplete`，只核对传输并标为残缺。失败目录不得复用。副本恢复会再创建相邻的 `recovered_UUID`，只尽力提取能解码的消息，仍标为 INCOMPLETE。优先在主机工作副本操作，保留第一份导出物不变。

在研发仓库根加载 [离线分析环境](analysis.md)，不要 source 旧版 PX4 消息，确认导出目录内容后运行。

```bash
COPY='/主机路径/新的导出批次'
SESSION="$COPY/实际会话ID"
python3 tools/flight_ops/export.py --verify "$COPY"
python3 -B -m tools.flight_recorder check "$SESSION"
python3 -B -m tools.m9_e0 "$SESSION" --out "output/m9-e0/实际会话ID"
```

如需恢复，先将原导出物中的会话复制到新的工作目录并执行 `python3 -B -m tools.flight_recorder recover /工作副本/会话ID`。板上必要时使用 `/bin/bash tools/flight_ops/run.sh recover "$SESSION"`。不要修改原始 SQLite、元数据、接收索引或校验清单。

将 `metadata/notes.template.json` 复制到独立资料目录填写。人工导入对应的 PX4 ULog 与参数快照，保留原件和来源。分析时可追加 `--ulog 飞行.ulg --params 参数.params --notes 记录.json`。分析输出目录每次取新名。未对齐或缺失的数据按报告标注处理，详见[分析说明](analysis.md)。
