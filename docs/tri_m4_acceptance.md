# Tri PreGME M4 参数、状态和只读影子验收

**2026-12-28，M4 软件与隔离回放通过，飞行输出等价性未完成验收。** 模式 0 和 1 均未创建飞控输入发布者，未观察到飞控输入消息。相同合成指令经原生 Tri 分配器回放，六电机、六倾转输出逐位相同。缺少独立运行的 Tri 闭环及执行器遥测，无法证明两模式在飞行中的输出等价。按[项目规划第 7 节 M4](../Dragonfly_PreGME_软件实现与代码推进规划.md)，**退出门槛未全部满足，止于 M4**。

本轮基于 `0835c8c9edca8e4211c8a87be9aaf273626a5367`、[M3 验收](tri_m3_acceptance.md)、[M1 八路契约](tri_m1/uorb_contract.md)、[参数字典](tri_m1/parameter_dictionary.md)和[公式表](tri_m1/formula_traceability.md)。参照 ESO-simple-quadcopter `a74384fab908635cebf168765cf49620a139f316` 的 M4/T09 任务书、报告和探针。采用相同的 10 s 原生、60 s 影子窗口及资源门槛。未移植 x500 推力坐标、惯量、解锁或 Offboard 流程。

## 运行边界和实现

- 原始 Tri 源码为 `/mnt/e/subjects/PX4-Autopilot-Tri` 的 `tri-restore` 工作树，v1.16.0，基提交 `6ea3539157ca358c70a515878b77077af7d4611d`。35 个递归子模块在内共 38,456 项，前后清单 SHA-256 均为 `a51ed3a89e1ab020fc17d13186920452cbc998de30271012144d0014ad1c0f4c`。原始 PX4、px4_msgs、M2 黄金数据和论文参数未修改。未启动飞控主程序、桥、硬件或主动控制。
- 实查 `PositionControl.cpp:225–233,296–304`，三轴推力原生为 NED，经姿态、角速率链原样传递。`ControlAllocationTriVector.cpp:44–84,130–143` 内部才将力以 Rᵀ 转入 FRD。角速度和力矩属 FRD，R 从 FRD 映到 NED。按 `ControlAllocator.cpp:629–636`，推力残差用 NED，力矩残差用 FRD，均不注入观测。原生已知加速度为 24.5·(x,y,min(z,0))+(0,0,9.80665) m/s²，力矩分别乘 (38,38,25) N·m。8 kg 仅是分配器尺度。
- [影子加载器](../src/pregme_control/src/shadow_profile.cpp)核验模型及论文原始字节的组合摘要，另以编译期固定值防止配置和摘要被一起替换。从已核验论文参数读取位置增益、包络、预设轨迹与标称 5.40+2.32 kg。没有 Tri 实测惯量，**姿态 ESO 始终 NeedsReset，戳及 dt 为 0**。未使用 M2 夹具惯量替代。
- [节点](../src/pregme_control/src/pregme_control_node.cpp)复用八路订阅、接收时钟、纪元、重置、参数及安全门控。[ShadowObserver](../src/pregme_control/src/shadow_observer.cpp)在位置回调内调用 M3 的 `TriPositionSegments`，按 S 选择不晚于它的最近参考 T、推力 S、力矩 S。三者各限差 60 ms，接收年龄上限 150 ms，均含端点。将 M1 推力窗口同样应用到新增两路配对，这是本轮保守的仿真假设，尚无真实到达时序证明。定长历史各 64 项。重复 T 不重算、不续期，重复 S 在入口丢弃。状态内最新接收戳可能晚于实际配对戳。
- 每拍重查八路门控和仿真时钟。首次或新段以当前速度初始化，dt=0，后续取位置 S 差，1–150 ms，前拍测量与输入零阶保持。水平双 NaN 可能是移动解锁，沿用 M1 与非法参考共同拒绝，保留原值，等待有限重锁，不跨段积分。位置误差达到开包络边界即作废，重建历史期间保留触边原因。无效时清空研究量，双精度结果超出 float32 可表示范围时拒绝。
- 模式 0 不推进数学状态，允许记录原生换算值。模式 1 只做影子。模式切换清段，累计计数保留。Tri 显式拒绝 2/3 及启用输出，`algorithm_ready()` 仍为 false，`decision.publish_control && output.valid && !tri_ && !shadow_` 保持原样。原有其他平台回归包含被拒绝的主动模式请求，未激活飞行输出。

## 参数与记录契约

沿用 M1 参数字典全部声明、类型和单位，没有增加控制参数。普通 Tri 默认 mode=0、输出 false、仿真时钟 false。影子必须使用 `tri_vector_ned_v1` 及仿真时钟，mode 仅 0/1，禁止外加占位参数。状态频率 1–100 Hz，默认 50 Hz。状态超时默认 200 ms，影子至少 150 ms，分配器 250 ms，飞行状态 750 ms。只有 mode 和保持 false 的输出开关可运行时设置。原子事务中重复键、越权参数或非法组合拒绝整笔变更。启动期拒绝受管命名空间中的未知参数、时钟及诊断重映射。非法启动沿用构造异常并退出，尚无运行期事件发布者，检查进程退出码和 stderr。

|配置|SHA-256|
|---|---|
|onboard_default.yaml|`e98b858352a201fc7f3fcf2d045d3c8045bc921611a2e82ad3a792a6cfaadd7e`|
|shadow_tri_vector.yaml|`959a2ec4e81ab4537492cee0348466ff0e8b3e810c15904893ab05b3f6862b05`|
|tri_vector_ned_v1.yaml|`abfb76cbf58638d9966584afd31ed543e013b5bca27d31889757e958397e5efe`|
|paper_default.yaml|`94e7b5f652d2a213a1756dad0d5513d9e047f2a97a4a06927ea2c67df31e1be7`|
|模型后接论文|`1631a7e3e4c0f310f57d6f081d108aa4b1414e0eb138ddfc6652281aeea4a1f0`|

**rosbag2** 使用 SQLite3、CDR、独立录制进程。精确订阅以下 12 路，开始发送前检查录制订阅者，结束后等待缓存写完与元数据落盘。保留 db3、metadata.yaml、构建时消息定义、输入摘要、覆盖参数、进程与探针日志、阶段时刻和图快照。不以 rosbag 接收时刻作积分时钟。

|主题|用途与有效性|
|---|---|
|`/fmu/out/` 下的 `vehicle_local_position`、`vehicle_attitude`、`vehicle_angular_velocity`、`vehicle_status_v1`、`control_allocator_status`、`vehicle_local_position_setpoint`、`vehicle_thrust_setpoint`、`vehicle_torque_setpoint`|按 M1 原始消息和 SensorDataQoS，合成状态 2 Hz，其余 100 Hz。记录端跟随源 QoS|
|`/clock`|隔离仿真时钟，用于校验，不是模型输入。状态中的 simulation_context_valid 含主动占位许可，保持 false，影子对齐另查时钟故障位|
|`/eso/pregme/status`|可靠、深度 10，墙钟定时 50 Hz。检查 active_mode、input_valid、八位 255、fault_flags、FIXTURE 水印、更新计数和采样戳。位置状态 0 仅初始化，1 已积分，7 待重置。h、创新用 m/s，扰动用 m/s²。位置包络余量为 ρ−abs(e) m，需求为 −T_vec N，按位置 ESO 戳读取。两项 FRD 原生推力、残差为 NaN，应用设定值始终为零|
|`/eso/pregme/tri_input`|与状态同频同发布戳，原始 NED 推力、残差及最新换算值。无效时两组换算均 NaN。对照 ESO 必须回查配对输入，不能直接套用最新指令|
|`/eso/pregme/safety_event`|可靠、深度 10，按故障变化、模式变化、时间异常、重置和运行时参数拒绝发出。核对 event_sequence、source、reset_count、reason 和故障位。参数拒绝事件独立于有效配置。同一状态周期内拒绝可合并|

保留原有消息字段布局，仅添加位置触边常量 268435456。β、滑模量和实际配对的参考 T、力矩 S 未另加在线字段。固定错相试验可由原始输入重建，任意异步流不能仅凭状态快照无歧义还原。未将离线重建量标为 ROS 实测。分配身份不能由八路或水印证明。

## 结果

WSL Ubuntu、ROS 2 Humble、Release、仅回环域 168。两次使用同一控制可执行文件。先预热 1 s，原生 10 s，切换初始化 1 s，再影子 60 s，随后注入故障并退回模式 0。合成输入为未解锁 POSCTL 水平姿态，推力、力矩和速度带周期变化，控制与参考错相半拍。预定判据见证据 `criteria.txt`。所有异常和切换帧另保存在全程录包中。

|指标|正式轮 probe3|复测 probe4|判据|
|---|---:|---:|---|
|原生有效状态|500/500|500/500|无 ESO 更新|
|影子位置已积分且有效|3000/3000|3000/3000|>80%，仅 M1 许可通道|
|飞控输入发布者 / 监测消息|0 / 0|0 / 0|均为 0|
|进程单核占用，原生 / 影子|5.200% / 5.183%|5.400% / 5.467%|影子 60 s 均值 <20%|
|绝对周期误差 P99，原生 / 影子|0.172 / 0.192 ms|0.221 / 0.182 ms|50 Hz 下 <2 ms|
|影子最大间隔 / 误差 ≥2 ms 次数|20.888 ms / 0|20.751 ms / 0|保留峰值|
|状态 / 三路诊断保守估计|37.4 / 46.0 KB/s|37.4 / 46.0 KB/s|<50 KB/s|
|录包文件码率|127.64 KB/s|127.60 KB/s|<1 MB/s|
|全程消息 / 时长|70,997 / 80.320 s|70,987 / 80.220 s|12 路计数与元数据一致|

- CPU 取进程 utime+stime 增量除以稳态实耗，影子 59 个相邻整秒采样区间最高约 6.01% / 7.00%。抖动取节点稳态发布间隔对 20 ms 的绝对偏差。诊断按各话题最大实测 CDR 字节数 748、88、84 各乘 50，十进制单位。文件码率取 db3 字节数除以元数据时长。未测网络封装、ULog、目标机调度或硬实时上界。含历史配对、两路指令和 M3 位置分段的 20 万次单测均值 0.614 µs，低于 T09 的 50 µs。
- [数值对照](../tools/tri_m4_review.py)用已录制的原始值和 M2 Python 分段接口从初始化开始独立推进。按 100 Hz 输入和计数复核无跨拍，按 50 Hz 状态取样。每轮 45,000 个标量，原限值为 10⁻⁵+10⁻⁶·abs(参考值)。两轮 h、创新、扰动、包络余量、力需求最大绝对偏差依次不超过 1.489×10⁻⁸、1.481×10⁻⁸、9.29×10⁻¹⁰、5.071×10⁻⁸、3.815×10⁻⁶。最小余量约 0.05 m。另将原 1,201 拍位置黄金数据转换为归一化 float32 消息量再对照，最差 1.951×10⁻⁶ 以内。验证数值一致性，未证明真实扰动辨识精度或连续时间充分条件。
- 每轮检查 89 次 ROS 图，节点只发布三路诊断及 ROS 自带话题。连续监视心跳、推力、力矩、命令、电机和舵机六类输入。取原生和影子前 10 s 各 1,000 拍，先核六轴输入逐位一致，再分别链接 M0 原版和 DDS 版目标，直接调用 `ControlAllocationTriVector::allocate()`，核实水平回退姿态。12 路都有变化，逐位差异 0/12,000，逐路均值差 0，低于参考门槛 0.01。两构建输出文件的 SHA-256 均为 `d5d60af2887a2bd0699013674be27446ead8845f74cec248089de9e6002044ef`。
- 上述结果只覆盖相同输入下的分配函数和节点零写入。输入由探针提供，分配器没有受 ROS 反馈驱动。M0 的 POSIX 入口和匹配模型缺失，DDS 表无执行器遥测。没有同次启动身份、独立闭环飞行轨迹、最终限速后输出或真实电调和舵机数据。未用 FRD 机型代替，未认定飞行等价通过。

## 故障与回归

|检查|结果|
|---|---|
|参数|额外 13 个启动反例全部拒绝，含模式、输出、摘要、未知键、时钟、超时和发布重映射。运行时同时申请 mode=0 和修改启动专用超时，整笔拒绝，模式保持 1，事件源 9、故障 16384|
|水平解锁、单轴 NaN、重锁|两类均置 2304，各窗口 20/20 帧无效，无旧估计。重锁后重新初始化。分类依据保存在原始字段|
|位置触边与恢复|3 m 注入持续 0.4 s，20/20 帧停止估计，报告 268435456，恢复后重新起段|
|分配失败、EKF 重置|分配失败置 32，重置事件源 1、故障 128、计数递增。断流和重置不延续旧估计|
|倒退、重复、时钟停滞|力矩采样戳倒退置 64，过期叠加 8192。位置重复不续期，出现位置超时。停时钟置 65536。各阶段恢复后重新有效，最后切回模式 0|
|事件完整性|录包器晚于节点启动，正式和复测包均含连续序号 2–47。复测探针另存序号 1–47 的原始 CDR，首条为零时刻缺输入，另 46 条解码后逐条与包一致。未补写原始包|

修改前四包 102 项通过。最终独立提交源码 99 项、叠加现场迁移的四包 106 项，均零错误、零失败、零跳过，含套件统计。M3 的 1,487,420 次逐项检查零失败。另有离线 Python 回归 136 项通过。新增 [Tri 分段测试](../src/pregme_control/test/test_tri_shadow.cpp)覆盖黄金量、未来值、重复参考、超时、999 µs、触边、重锁及计时。

**保留的失败。** `logs/03-plot-default` 记录用户目录 NumPy 与系统绘图库 ABI 冲突，改为系统 Python，未替换依赖。`dev-test` 初次漏列新增故障常量，补齐映射后原契约通过。`trial-probe` 中途查询写入中的 db3 导致 SQLite 锁冲突，保留 `probe1/` 残包，后续只在进程退出后查询。`trial-repeat` 的持续触边在清除历史期间交替报告等待配对，末帧断言失败，见 `probe2/events.csv`。修复故障原因保留后，以原判据重测。`07-stage`、`08-stage` 是工作区增量提取的上下文和脚本断言失败，未写入正式索引，09 从基提交重新生成。没有删除失败轮次、修改黄金数据、放宽容限或跳过门控。

## 证据与复核

证据根目录 `R=/home/ubuntu/Dragonfly_work/tri-m4/20261228T044606Z-yHxOoN`。主清单 `EVIDENCE.sha256` 含 7,979 个常规文件，清单 SHA-256 为 `caeed961b82a8c278fbd82e419daa0bd3504d5af2827c9fc28252c1356f3e719`。报告、后续复验与提交回执另封存。以下均相对 R。

|证据|路径|
|---|---|
|预定判据、命令、UTC、输出及退出码|`criteria.txt`、`steps.tsv`、`logs/*.{log,json}`、`reference/`|
|现场和配置|`before/`、`after/`、`frozen/`、`px4/`、`entry.json`、`final-config.sha256`、`source/`|
|构建和测试|`start/`、`dev/`、`trial/`、`base/`、`check/` 各自 build、log、ros 与 XML，另有 `offline.xml`|
|回放与曲线|`probe3/`、`probe4/` 下 bag、graph.jsonl、phases.csv、events.csv、reference.csv、observed.csv、metrics.json、comparison.png/svg。复测另有 `events.cdr.jsonl`。首轮和复测原始进程日志为 `logs/check-probe.log`、`logs/16-repeat.log`|
|分配器及对照|`scripts/host.cpp`、`host-{orig,dds,repeat}/`、`paired-dds/`、`probe3/{paired.bin,allocation.bin,actuators.csv,actuators.png,actuators.svg}`。链接前校验 M0 目标摘要，未重编原树|

**代码依赖与保全。** M1 的 Tri 消息、配置、接口选择及相关适配原本在未提交工作区。此次独立提交只含 M4 增量。单独检出提交可以构建、运行通用和分段测试，但没有 M1 迁移层，不能启动 Tri 配置。现场原有已跟踪差异逐行保留，其余文件按字节和权限核对。为独立复核，在仓库外归档 `source/m4-only.tar` 和 `source/tri-required.patch`，后者 SHA-256 为 `41f38930955556d1c00c601bf21941c026a2d608a0bc5cccfd19661427be7fb0`。补丁只在独立目录还原已有 config、src 依赖。已验证重建后的 98 份源码、配置及工具与实测现场一致。不要在当前工作区重复应用。

在 WSL、Humble、`/home/ubuntu/px4_ros2_ws` 及 M0 的 A/original 构建仍可用、回环域 148、150、168 空闲且无飞控桥时运行。脚本在同级新目录重建，不覆盖原始证据。独立 [探针](../tools/tri_m4_probe.py) 和 [复核工具](../tools/tri_m4_review.py) 分开运行，复验脚本包含调用方式。

```bash
set -e
cd /home/ubuntu/Dragonfly_work/tri-m4/20261228T044606Z-yHxOoN
sha256sum --quiet -c EVIDENCE.sha256
scripts/reproduce.sh
```

独立复验已在同级目录 `../repeat-ivR04nxA` 完成，构建、106 项测试、采集、数值复核、事件、分配器和绘图全部通过。影子有效 3,000/3,000，单核 5.383%，P99 为 0.371 ms。分配输出与正式轮逐字节相同。目录内 `SHA256SUMS` 摘要为 `151e3cbe4514cac390648c1f942c584f4fc2ec4b34b5afbfd54f2ec3996efc9b`。

回退单位为本次 M4 独立提交。保留迁移现场后只反向撤销 M4 差异。无需改动飞控或参数。本轮未进入 M5，未推送。
