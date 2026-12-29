# M9-E0 · 主机验证与交付清单

2026-12-29。交付结论见[总览](README.md)。此处所有试验均为主机隔离、合成或离线读取。未打开真实串口、接入实机 DDS、访问鲁班猫、运行第二个 Agent 或实际服务，未改变飞控、原始归档或其他工作树，未提交、未推送。

## 基线与差异

| 路径 | 分支及 HEAD | 开始状态 |
|---|---|---|
| ESO-simple-quadcopter | codex/m9-c1-a-dds · `0d92b5752b790ebef75d4d939e917fb716959cd2` | 干净，实际分支与早期 README 规划名不同 |
| ESO-onboard | codex/onboard · `f744eb535e03939c9b10f5535e569be70004ec6f` | 干净，未用作导出目标 |
| ESO-m9-d0 | codex/m9-d0-shadow · `c67955ef4fae35e909608113d8edeaacb18e23c7` | 干净 |
| ESO-m9-d4-1 | codex/m9-d4-1-trace · `98ee3a7f4b07980e1956eca6a79a43a1dda90474` | 干净 |
| PX4-Autopilot-v1.18.0-hil | codex/v1.18-hil · `935addf1d6bec6e955b155494a52e7eb4b750eb3` | 已有 jMAVSim、CUAV 板配置和 DDS YAML 变更，保留原状 |

已对照 [M0 封板](../m9_c2_k_m0_seal.md)、[C2-J](../m9_c2_j.md)、[旧服务说明](../m9_agent_service.md)、<code>~/px4-hil-artifacts/m9-c2-k-m0-seal-20261227-1206/</code> 下的 release、results/post-final.json、板端工作区路径与启动证据。重算封板 ZIP 为 `09a7f7b2ce50d52369df6dad51b90380ee0d1300a676e7cb1ed1e83016746e1d`，发布镜像为 `05c5de71234da6a1c720dc6da221fe3d8ad3b32e49a9e308eb7d2fe6bfa907ce`。板上历史 C2-J 摘要为 `c19587d957bbba4b777d106d9b296fbe610f605df03d48ea11ff080ca0f2b722`，CRC 13D198E5 属于飞控固件。封板时双服务已启用且活动，TELEM2 ↔ UART0_M2、1500000 bit/s、DMA。旧 921600 模板与“尚未部署 C2-J”的记录均早于封板。E0 安装器不会覆盖它们。原 [c2k_record.cpp](../../tools/m9/c2k_record.cpp) 的上锁、限时和外部租约判断保持原样。

D0 复核 P1、只读模式和时间保护，历史主机三构建为 79/86/90 项。D4.1 查验隔离测试合同、报告和逐轮统计，三轮正常达 L3、三轮故障整段保留 L2，共 44,510 条回调、7,809 次积分，仅为合成同进程证明。E0 是独立订阅者，不声称恢复内部选样、积分顺序或完整发布生命周期。未并入这些分支的控制、标定或跟踪接口。

## 实际话题

[逐项核对表](../../output/m9-e0/audit/interfaces.csv)列出完整名称、类型、版本、声明限频、QoS 及 SHA-256。<code>~/px4_ros2_ws_v118/src/px4_msgs</code> 无独立 Git 元数据。已比对其消息源文件、Humble 安装件、定制 PX4 消息、实际 dds_topics.yaml 及生成的 dds_topics.h。DDS YAML 摘要为 `b1db722f5fcee6102ea45cdbf42dc4cef953adf8c7c9eb978e40527871b61788`。声明发布不保证运行时一定出数，版本和出数仍需上板复核。

- 11 路核心均预注册。PX4 九路为 vehicle_local_position_v1、vehicle_attitude、vehicle_angular_velocity、vehicle_status_v4、control_allocator_status、vehicle_local_position_setpoint、vehicle_thrust_setpoint、vehicle_torque_setpoint、timesync_status，另有 ESO 的 status 与 safety_event。
- 扩展十路为 manual_control_setpoint、vehicle_land_detected、battery_status_v1、vehicle_control_mode、vehicle_global_position、vehicle_gps_position、estimator_status_flags、failsafe_flags、sensor_combined 和 input_rc。GPS 类型为 SensorGps。定制导出和生成头文件均包含 InputRc，YAML 上限 10 Hz。未收到时不补零。
- actuator_motors、actuator_outputs、esc_status、vehicle_imu_status 未列入本机 DDS 输出，依赖实际 ULog。归一化指令不作物理力和力矩，输出不作实测 RPM。没有独立标定与真值时保留证据缺口。

## 测试证据

| 入口 | 结果与边界 |
|---|---|
| [专项 pytest](../../output/m9-e0/tests.log) | 69 通过，含录包器 34、运维 6、分析 29。另有下列端到端与历史验证 |
| [原有 Python 回归](../../output/m9-e0/pregme-system.log) | 164 通过，系统 NumPy 1.21.5。首次误用 D1 的 NumPy 1.26.4，旧姿态黄金向量出现逐字节差异，在 pytest 生成长差异期间中断。系统版本再生逐字节一致，无改动基准 |
| [封板重算](../../output/m9-e0/audit/historical.json) | 摘要匹配后读取 ZIP 内 long.z，正式 180 s 八路 90,367 帧，时间异常 0。179 次 DDS，最大 RTT 6.083 ms、残差绝对最大 1.536 ms，719 次图检查无写端。9,004 帧故障 34 全部保留。仅复核已有摘要字段 |
| [历史 ULog](../../output/m9-e0/history-c2-f/index.html) | C2-F 原件 310.323 s、18 图，未与合成 ROS 拼接。错误配对反例未匹配任何锚点 |
| [端到端](../../output/m9-e0/example.log) | 32 s，21 路、29,280 条、2 卷。按路完整 CDR 顺序哈希一致，逐帧解析，原生 SequentialReader 在副本遍历两卷。未启用真实 DDS |
| [中文报告](../../output/m9-e0/example/report/index.html) | 一次仅解锁、两次合成飞行、两个悬停候选。63 帧故障 34，随后 2、0。32 个同交换锚点，拟合漂移约 −15 ppm。48 张矢量图，Node 模拟 DOM 验证旋转、区间、复位、数值及下载处理器，Edge 本地无头渲染检查版面 |
| [断线与恢复](../../output/m9-e0/isolated/dds.json) | 私有网络与 IPC、独立共享内存、域 93。通过本地 SSH 退出、终端关闭、重登、私有 lo 下线、PTY 串口中断及恢复、模拟桥重建和 SIGTERM。7,524 发出并读回 7,524 条，59 次图检查。发现短节点名计数问题，改为完整命名空间后复验通过 |
| [断线报告](../../output/m9-e0/isolated/report/index.html) | 断流明确标出，模拟桥不在场时缺失唯一 ESO 节点，软件只读证据不足。未因资料封存通过而改判 |
| 故障与恢复 | 临时进程写完 256 条后对自身 SIGKILL，检测缺少封存清单，从数据库副本恢复 256 条并解码。损坏末卷时抢救可读卷。两者原件前后摘要相同，副本保持 INCOMPLETE。进程崩溃不能证明硬断电零丢失 |
| [精简构建](../../output/m9-e0/build.log) | 用临时 Git 索引写树模拟未提交版本，实际执行白名单导出。64 文件，4 包 Release，v1.18 C1 read-only ON，安装配置一致、21 路序列化回读。未更改用户分支或索引 |
| 安装与运维 | systemd-analyze verify、脚本检查、普通用户模拟根、版本切换及回退、拒绝未知目标和重复启动、导出后字节复核及篡改拒绝。系统服务启停只用替身。未实际运行板端 systemd |

测试覆盖延迟发布、解锁未离地、多架次、恢复后续记、飞控重启的对时纪元变化、Agent 替身重建、异常退出再开、低空间、慢盘、队列丢新、RMW 报失、缺路、零戳、重复、回退、未来、超龄、RTT 边界、失信与两次重建、无效位置、分配未达成、图上意外写端和异常模式。意外控制写端使用纯内存图对象，无真实发布者。另验中文目录、相同时钟及回退、哈希与序号篡改。没有依据宣称真实飞控重启或设备通信恢复已经实测。

## 压力、存储与剩余风险

| 主机直接投递 | 常规负载 | 双倍负载 |
|---|---:|---:|
| 每组关闭和开启时长 | 各 150 s | 各 90 s |
| 消息速率 | 915/s | 1,830/s |
| 关闭 → 开启单核 CPU | 5.40% → 15.41% | 10.00% → 28.89% |
| 关闭 → 开启峰值 RSS | 61,924 → 73,556 KiB | 61,636 → 73,532 KiB |
| 入包并全部读回 | 137,250 | 164,700 |
| 队列峰值 / 4096 | 24 | 42 |
| 最大排队 / 单次写入 | 22.19 / 21.91 ms | 10.86 / 8.48 ms |
| 队列溢出 | 0 | 0 |
| 文件合计 | 33,054,555 B | 39,476,857 B |
| 平均文件增长 | 220,371 B/s | 438,643 B/s |

[常规记录](../../output/m9-e0/steady.log)　·　[双倍记录](../../output/m9-e0/stress-2x.log)　·　[隔离场景细节](scenarios.md)

CPU 包含生成、序列化、摘要和录包，未计真实 Agent、ESO 和板端竞争。两组调度条件不同，峰值非单调。以常规合成负载算约 0.79 GB/h，双倍负载约 1.58 GB/h，均不含另取的 ULog、报告及副本。实机建议按每小时至少 2 GB 预算再加 2 GiB 保留线，另备导出和恢复空间。实际以板端高峰复测为准。

主机常规组 `/proc/self/io` 中 write_bytes 差分平均约 8.45 MB/s，明显高于最终文件增长。SQLite 日志、索引与检查点会增加写入量，此值也不等于物理闪存磨损量。板端须测储存介质延迟、耐久、温度、队列与原双服务时序。Python 写线程与回调仍共享进程及解释器，严重 I/O 卡顿可使 DDS 缓冲也积压。Humble 的同次 take 元数据接口依赖当前 rclpy 实现，需在板端实际收数复核。

SIGTERM 正常路径排空和封存。强制中止可能损失队列中最多 4096 个待处理项、正在写入的项、DDS 未取样本、未刷新的索引和内核缓存。介质故障可能影响更多文件。1 秒资源采样和分卷大小不是丢失上限。不得在停录或校验未完成时直接断电。图采样、Best Effort 及 RMW 观测均无法保证全链路零丢失。

## 可复验命令

从仓库根目录使用独立的主机终端执行。下列步骤仅处理文件和临时目录。实际隔离 DDS 测试命令及依赖见[场景复验](scenarios.md)。

```bash
mkdir -p output/m9-e0
run=$(mktemp -d -p output/m9-e0 repeat.XXXXXXXX)
export OPENBLAS_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
PYTHONNOUSERSITE=1 python3 -B -m pytest -p no:cacheprovider -q test/pregme --assert=plain
source /opt/ros/humble/setup.bash
source "$HOME/px4_ros2_ws_v118/install/local_setup.bash"
source install/eso_interfaces/share/eso_interfaces/local_setup.bash
python3 -B -m pytest -p no:cacheprovider -q tools/m9_e0/tests tools/flight_ops/tests test/m9_e0
PYTHONPATH="$PWD:$PYTHONPATH" python3 -B test/m9_e0/audit.py "$run/audit"
python3 tools/flight_ops/install.py --dry-run
python3 tools/flight_ops/install.py --stage "$run/stage"
bash test/m9_e0/run.sh sample "$run/sample"
node tools/m9_e0/tests/chart.cjs "$run/sample/report/index.html"
```

研发生成物在 Git 已忽略的 output/m9-e0 下。早期试跑未覆盖，首次 first 在主程序入口尚未写入时中止于校验调用，后续已单独重验并完整重跑。以上链接指向采用的结果。可交付包保留本次工作树快照与修改状态，未创建新提交。[专用包校验记录](../../output/m9-e0/kit-validation.log)包括解包、两次模拟安装、版本回退以及用安装后的程序复核 29,280 条原始 CDR。

## 文件清单

- 修改 `README.md`、`docs/branch_workflow.md`、`tools/export_onboard.py`、`tools/onboard/README.md.in` 与 `tools/onboard/gitignore`。
- 新增根入口 `flight_start.sh`、`flight_status.sh`、`flight_stop.sh`、`flight_check.sh` 和 `config/flight_recorder.json`。
- 新增 `tools/flight_recorder/` 中的 `__init__.py`、`__main__.py`、`topics.py`、`ros.py`、`recorder.py`、`quality.py`、`archive.py`。
- 新增 `tools/flight_ops/` 中的 `files.txt`、`eso-flight-recorder.service`、`run.sh`、`install.py`、`export.py`、主机专用 `bundle.py`、`tests/test_ops.py`。打包白名单中的只读 YAML 是原件，不改动。
- 新增 `tools/m9_e0/` 中的 `__init__.py`、`__main__.py`、`data.py`、`alignment.py`、`phases.py`、`review.py`、`figures.py`、`report.py`、`report.css`、`chart.js`、`tests/test_analysis.py` 和 `tests/chart.cjs`。
- 新增 `test/m9_e0/` 中的 `audit.py`、`capture.py`、`dds.py`、`run.sh`、`synthetic.py`、`test_recorder.py` 和 `verify.py`。
- 新增 `docs/m9_e0/` 中的 `README.md`、`operations.md`、`analysis.md`、`scenarios.md`、`verification.md` 和 `experiment.template.json`。
