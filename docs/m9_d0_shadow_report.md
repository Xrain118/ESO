# M9-D0 单机四旋翼 Mode 1 只读影子软件报告

2026-12-27，Ubuntu 主机、ROS 2 Humble、Release。**主机离线软件验证通过，实机标定和实机 Mode 1 验收未完成。** 候选安装只有未标定模板，默认 Mode 0，控制关闭。未连接飞控串口、鲁班猫或真实 DDS 域，未修改固件、PX4 源码、参数、板端软件、历史证据或机载分支。未部署、推送、解锁、发出实机指令或开展飞行测试。

[参数与 P1 接口](parameter_dictionary.md) · [硬件模板](../config/px4_v118_shadow.yaml) · [话题和有效性契约](uorb_contract.md) · [测试摘要](evidence/m9_d0/summary.json) · [本机证据摘要清单](evidence/m9_d0/SHA256SUMS.txt)

## 1. 基线与可追溯性

- 只读核查了 README、[M0 封板](m9_c2_k_m0_seal.md)、[C2-J](m9_c2_j.md)、[C1-A](m9_c1_a.md)、参数字典、uORB 契约和[分支流程](branch_workflow.md)。实际工作区 `/home/ubuntu/ESO-simple-quadcopter` 在 `codex/m9-c1-a-dds`，与本机 `codex/simple-quadcopter` 同指向 `a74384fab908635cebf168765cf49620a139f316`。有 14 项已跟踪修改、129 个未跟踪文件，含 C2-J 守护、测试和工具。直接从 HEAD 重建会漏掉它们。
- 新 worktree 为 `/home/ubuntu/ESO-m9-d0`，本地分支 `codex/m9-d0-shadow`。按原工作区实际内容复制 src、tools、config、README 和顶层 docs/*.md 的差异，独立基线提交 `0c929d32d0e67bff5dea708a463dee0bd01206ec`，未复制未跟踪的原始实验目录。D0 实现提交 `3ef94745398645804a37b516422350abd9ef549d`。原工作区状态与 217 项研发文件摘要复查一致，见 `~/m9-d0-runs/original.{status,sha256}`。未重置或清理用户文件。
- 本地 PX4 树 `/home/ubuntu/PX4-Autopilot-v1.18.0-hil` 的 HEAD 为 `935addf1d6bec6e955b155494a52e7eb4b750eb3`。部署事实引用最终封板记录。方案 A、CRC `13D198E5`、1.5 Mbit/s、UART0 DMA，固件 SHA-256 `05c5de71234da6a1c720dc6da221fe3d8ad3b32e49a9e308eb7d2fe6bfa907ce`，鲁班猫 C2-J 二进制 `c19587d957bbba4b777d106d9b296fbe610f605df03d48ea11ff080ca0f2b722`。本机重算封板 ZIP 摘要 `09a7f7b2ce50d52369df6dad51b90380ee0d1300a676e7cb1ed1e83016746e1d` 与记录一致。没有在线核验设备。封板 180 秒的 9,004 帧均为 Mode 0、输出关闭、故障 34（位置和分配器）；该条件会阻止 D0 积分。
- 历史测试基线为 C1-A v1.16 的 78 项、v1.18 的 72 项及 Python 164 项。C2-J 记录为 13 个 CTest 项目、12 个时间边界用例及三轮旧数据误判 0/102。CTest 项目与 colcon 汇总的细项口径不同。本轮另做实际回归，未复用旧测试结论替代运行。

## 2. 安全边界

| 项目 | 原 v1.18 C2-J | D0 硬件候选 |
|---|---|---|
| 选择 | 已批准的 v1.18 消息集，PREGME_V118_READONLY | 同一消息集，另需 PREGME_D0_SHADOW=ON。v1.16 请求 D0 时 CMake 失败 |
| 模式 | 仅 0 | 默认 0，完整测量标定才允许 1。启动和热更拒绝 2、3 和输出开启。运行期只接受单个 mode 参数 |
| 发布 | 无 PX4 控制写端，保留旧诊断 | 独立 main 和节点，唯一发布者为 /eso/pregme/status。无 Offboard、VehicleCommand、推力、力矩、补偿、执行器发布或控制候选。拒绝业务话题重映射 |
| 输入 | 原八路、DDS 对时，旧节点还有比力诊断 | 固定八路和 TimesyncStatus 共九路。无真值、比力、解锁或 Offboard 依赖 |
| 质量与时龄 | 两条合格 DDS 对时、时间段下界、高水位、剩余预算、双时钟超时 | 直接复用原 SourceTimeGuard、SourceSampleTime、TimestampTracker。飞控状态新鲜回退还要求重新建信 |
| 超时 | Mode 0 飞控状态 750 ms，分配器 250 ms，其余 200 ms | 单独启用 Shadow 飞控状态 750 ms，分配器和参考不变，五路 ESO 输入默认 150 ms、最大 200 ms。SITL 与主动模式不继承覆盖 |
| 参数 | 既有 Shadow 要求仿真夹具和对角惯量，回转半径限 0.1 至 0.4 m | 独立 P1 schema 1，完整质心 FRD 惯量、正定和主惯量三角约束。未验证模板不能实例化观测器。无 x500 默认替换 |

原 `pregme_control_node.cpp` 和 `runtime_config.cpp` 仍服务于旧路径。D0 通过独立配置读取器和节点隔离，未删除其安全门。原 `known_input.cpp`、`eso.cpp` 和控制律均无修改。D0 用原生推力及因果姿态调用 position_known_input，用角速度和原生力矩调用 attitude_known_input，调用原 VariableGainEso 在两条采样时间线上独立积分。速度采用 NED，角速度采用 FRD。

每次回调先复核旧缓存，防止新到达的消息盖住已发生的断流。拒收未建信、时间段外、零戳、采样晚于发布、未来、超龄或倒退样本。重复不续期。通过门控的样本才进入历史。每个历史项携带自己的双时钟剩余预算，因果配对后检查该项，并在积分前复验 RK4 实际沿用的前次测量、推力与姿态或力矩。门控失效、切换、估计器重置或配对与积分失败均清空两通道和历史。Mode 1 的参考仅作诊断。未初始化时不能仅凭 input_valid 认定 ESO 有效。

## 3. 验证结果

| 主机回归 | 结果 |
|---|---|
| v1.16.2 SITL 独立四包 | colcon 79 项通过，0 错误、0 失败、0 跳过。保留原 SITL 控制测试，未重新开展 Gazebo 飞行矩阵 |
| v1.18 C2-J 兼容四包 | 86 项通过，0 错误、0 失败、0 跳过。原 C1 注入拒绝 8 个启动配置、4 个热更，正常窗口 200 帧 |
| v1.18 D0 四包 | 90 项通过，0 错误、0 失败、0 跳过。包含原测试及新增历史预算、因果配对、非对角惯量和时间上限测试 |
| Python | test/pregme 164 项通过 |
| 干净安装 | 三个独立安装均启动成功，各观察 20 帧默认状态，分别核对 8、9、9 项消息。每个拒绝缺项、重复替换和摘要错误三种清单。另从 git archive 关闭测试构建四包，启动成功，只有未标定 YAML 和 D0 节点，无测试入口、夹具或部署服务 |
| 配置负例 | v1.16 消息构建 D0 按预期失败。未标定安装拒绝 Mode 1/2/3 和输出热更。每轮另拒绝 30 个启动请求、7 个运行期请求，含非对称/非正定/不满足三角关系的惯量、篡改质量、时序错误、越权重映射、测试身份、非法增益和合并更新 |

上述细项有重叠，不作跨套件累加。v1.16 SITL 原节点在其独立网络中仍创建四个控制话题发布者，原仿真控制测试保留。零控制发布者断言适用于 v1.18 只读路径。D0 目标开启时，旧节点只用于编译兼容回归，不作为 D0 安装入口。

### C2-J / C2-K 既有工具

- 在本次兼容构建上运行 run_c2i_offline.sh --c2j，复用旧 history.json 和 c2j_audit.py。100 阶段、26,268 次注入、2,865 帧状态、272 次图检查。旧版 CSV 复算 57/102 误判，本次 0/102，四个旧分配器窗口回显 0/84，新鲜对照 110/110。
- 用 build_c2k_replay.py 和 run_c2k_offline.sh 回放 12 月 24 日 gate/events.bin，原始 SHA-256 为 `c28027deb1cc67609a058268fb374fd2a4c0b99096181046ba74db270c4cf559`。守护与独立判定在 1,500 拍、15,016 条业务输入上无差异，误收、误拒均 0。30 条对时中 RTT 10.304 ms 一次，28.146 s 失信，29.145 s 恢复。**该历史窗口连续对时仍未通过，输入健康帧为 0**。此回放验证保护行为，不能用作有效 Mode 1 数据。

### D0 专项隔离回放

每轮使用新网络、IPC、挂载和用户命名空间，仅 lo，私有 /dev/shm，环境从空白初始化。独立构建和测试仅使用 91、93，未使用 95。三轮扩展回放的网络标识分别为 4026532383、4026532349、4026532285，IPC 分别为 4026532362、4026532346、4026532284。注入频率依次为 50、50、100、2、50、50、100、100 Hz。合成入口与安装入口链接同一个 d0_node 静态库，唯一选择差异是 main 固定的身份策略。合成配置只在各测试目录创建，身份 synthetic_test_only，摘要 `47dc5cc52777d20ef7cba6ff1ccc5f23427c8a1e3d63a47ba3b7a2dc21f97e0c`。

| 轮次 | 阶段 | 状态发送调用 / 订阅接收 | ROS 图检查 | 可见位置 / 姿态积分样本 | 节点两路累计积分 | 控制发布者 / 命令 |
|---|---:|---:|---:|---:|---:|---:|
| trial1 | 55 | 958 / 958 | 400 | 542 / 555 | 1679 | 0 / 0 |
| trial2 | 55 | 958 / 958 | 400 | 543 / 557 | 1684 | 0 / 0 |
| trial3 | 55 | 958 / 958 | 400 | 542 / 556 | 1681 | 0 / 0 |
| trial4 | 59 | 967 / 965 | 404 | 555 / 571 | 1712 | 0 / 0 |
| trial5 | 59 | 968 / 967 | 404 | 560 / 574 | 1723 | 0 / 0 |
| trial6 | 59 | 968 / 967 | 404 | 557 / 573 | 1718 | 0 / 0 |

- 前三轮和扩展三轮使用相同候选二进制。每轮未解锁、非 Offboard 的正常窗口为 83/83 帧有效。覆盖 0→1→0→1、八路分别未来戳、约 6.945 秒旧分配器、旧采样新发布、重复不续期、普通回退、飞控状态回退、断流、无效四元数、分配器不达成/停机掩码/预检、failsafe、非有限推力、EKF 重置、对时中断、单条对时、跨段旧状态、超限 RTT 和恢复。扩展三轮额外记录 injections.csv，逐次检查切换和断流恢复后的单个测量，两路状态 Initialized、dt=0、积分计数不变，随后恢复积分。
- 在测试进程启动前加载仅供测试的 RMW 记录器，直到退出。所有 publisher 创建调用均只指向 /eso/pregme/status。逐条检查发送的模式、输出开关、Offboard 准备位、推力和力矩输出均满足限制。另扫描整个 /fmu/in/ 前缀，订阅命令、Offboard、推力、力矩、补偿通道。六轮 5,777 次状态发送调用、2,412 次图检查，控制输出始终关闭，未见控制命令或请求。
- 可见积分数按订阅端正 dt 的不同源戳计，50 Hz 诊断不能覆盖所有 100 Hz 更新。逐条检查发送端非零 ESO 配对戳来自注入集合，因果差不超过 60 ms，总年龄不超过 150 ms，失效状态不携带估计。单测另外构造“较新但在测量未来的输入掩盖已超龄旧样本”和“旧保持力矩到期、已有更新力矩”的反例，两者均在积分前被拒。没有发现未经验证的历史进入积分。这里没有将诊断采样率当作全量内部积分跟踪。
- 试验构建安装目标 SHA-256 为 `2ca2e055288a342fc3582c366177b93483825e9d3c6b418006666579cf677b77`，合成入口为 `8914410bbedaf93f2e786445ea491104a69106fa5dc2e413bed8b395323df6d2`。关闭测试的独立干净安装为 `f8e5eba55f51b9c80922d5e7362c9702335910e42cfae6a6730efbaf7eb45134`。这些均为主机二进制。

## 4. 复现

使用 WSL Ubuntu、Bash、ROS 2 Humble、Fast DDS、colcon、g++、Eigen3、OpenSSL 开发包、nlohmann-json3-dev、PyYAML、pytest，以及原有两个消息工作区 `~/px4_ros2_ws`、`~/px4_ros2_ws_v118`。需可用的用户、网络、IPC 和挂载命名空间。隔离失败立即退出。所有运行例子都在主机隔离环境内执行，不要独立启动注入程序。各子目录须全新，禁止复用旧安装空间。

### 三套构建、单测与独立回放

```bash
set -eo pipefail
cd /home/ubuntu/ESO-m9-d0
R=$(mktemp -d)
A=$HOME/px4-hil-artifacts
J=$A/m9-c2-j-20261224
for v in sitl c2j shadow; do
  bash tools/m9/d0_build.sh "$v" "$R/$v" 2>&1 | tee "$R/$v.log"
done
bash tools/m9/d0_isolate.sh 118 "$R/python" bash -ec '
  cd "$REPO"
  python3 -B -m pytest -q -p no:cacheprovider test/pregme'
for n in 1 2 3; do
  bash tools/m9/run_d0.sh "$R/shadow/install" "$R/trial$n"
done
```

d0_build.sh 将构建、安装、日志分置于每个新目录的 build、install、log 下。前两套显式关闭 PREGME_D0_SHADOW，第三套开启。当前 run_d0.sh 使用最终 59 阶段版本，新的轮次从 1 开始编号。原 55 阶段证据单独保留。核查每轮 summary.json、cases.json、reject.json、isolation.json、graph.json、publishers.log、injections.csv 和 node.log。

### 安装与清单负例

```bash
for v in sitl c2j shadow; do
  ver=118
  if [[ $v == sitl ]]; then ver=116; fi
  bash tools/m9/d0_isolate.sh "$ver" "$R/launch-$v" bash -ec '
    export ROS_DOMAIN_ID=93
    source "$1/local_setup.bash"
    python3 -B "$REPO/tools/m9/d0_launch_check.py" "$2"
  ' launch "$R/$v/install" "$v"
done
mkdir "$R/clean-src"
git archive 3ef9474 src config tools/m9/d0_isolate.sh tools/m9/d0_launch_check.py tools/m9/c2k_format.py | tar -xf - -C "$R/clean-src"
(
  cd "$R/clean-src"
  bash tools/m9/d0_isolate.sh 118 "$R/clean" bash -ec '
    colcon build --base-paths "$REPO/src" --cmake-args -DBUILD_TESTING=OFF -DPREGME_D0_SHADOW=ON -DCMAKE_BUILD_TYPE=Release'
  bash tools/m9/d0_isolate.sh 118 "$R/launch-clean" bash -ec '
    export ROS_DOMAIN_ID=93
    source "$1/local_setup.bash"
    python3 -B "$REPO/tools/m9/d0_launch_check.py" shadow
  ' launch "$R/clean/install"
)
if bash tools/m9/d0_isolate.sh 116 "$R/negative" bash -ec '
  source "$1/local_setup.bash"
  cmake -S "$REPO/src/pregme_control" -B tmp -DPREGME_D0_SHADOW=ON
' test "$R/sitl/install" >"$R/negative.log" 2>&1; then exit 1; fi
grep -F 'D0 requires the v1.18 nine-schema profile' "$R/negative.log"
```

### 历史复核和本次证据校验

```bash
I=$R/c2j/install
bash tools/m9/run_c2i_offline.sh "$I" "$J/history.json" "$R/history-j" --c2j
bash tools/m9/d0_isolate.sh 118 "$R/jaudit" python3 -B "$PWD/tools/m9/c2j_audit.py" "$J/baseline" "$R/history-j"
bash tools/m9/d0_isolate.sh 118 "$R/kbuild" python3 -B "$PWD/tools/m9/build_c2k_replay.py" "$I"
bash tools/m9/run_c2k_offline.sh replay "$I" "$A/m9-c2-k-20261224-1955/gate" "$R/history-k"
# 校验本次实际保留的文件，独立重跑的时间戳和构建目录会不同
E=$PWD/docs/evidence/m9_d0
(cd ~/m9-d0-runs/final && sha256sum --quiet -c "$E/SHA256SUMS.txt")
```

## 5. 失败、异常与风险

- 环境准备时 PowerShell 替换换行的参数类型不匹配，改用字符串替换；WSL 曾输出 localhost 代理提示，实际测试从空环境启动。Git LFS 未安装，继承的 post-checkout 钩子使 worktree 创建命令返回非零，post-commit 也有提示。核实新工作树已建立，校验源码快照和提交成功；未更改钩子，未拉取大文件。
- 第一次隔离探测引用宿主挂载的 /sys/class/net，检查未通过，未运行 ROS。改为在命名空间内用 ip 枚举，仅有 lo，并核对命名空间与共享内存。首次日志展示用了不兼容的 tail 参数，直接读取原日志核实通过。初次增量编译新测试目标因旧 Makefile 尚未重新生成报错，保留 `~/m9-d0-runs/rebuild.log`，全量重建恢复，另用干净目录复测。colcon 向全部包传入开关，eso_interfaces 与 pregme_core 提示未使用该选项，两个消费开关的包正常生效。
- 初版试跑 pilot 55 阶段通过，未计入六轮。扩展三轮订阅端比发送调用数分别少 2、1、1 帧，具体发生时点未定位。发送端逐条审计涵盖全部调用，接收端统计按实际收到的帧计，不宣称 DDS 零丢帧。历史 K 窗口原有对时失败仍保留。预期拒绝的配置详情逐例保存在各轮 reject.json，负构建见 negative.log。最终三套回归与六轮 D0 专项没有失败或跳过的必测项目。
- P1 尚无可核实的整机质量、质心、完整惯量、分母、增益或精度记录。未生成 measured_frd 配置，未用合成值冒充实测。已验证安装入口的默认拒绝、ROS 图与干净启动，正向积分由共用实现的非安装测试入口验证。实测配置的正向启动、物理量一致性、实际速率、链路抖动和板端资源消耗未验证。SHA-256 校验有效内容一致性，不认证测量来源。原生设定值也不等于实际旋翼作用力。
- 仅为固定桨轴 X 构型，按 FRD 横向推力严格为零、z 在 [-1,0]、每轴归一化力矩在 [-1,1] 检查。若实际参考含 NaN，参考位失效；若位置、分配器、原生推力或力矩等必要输入缺失，不能形成有效影子结果。接收超时、配对窗、积分限值和参数均需后续单独核实。D0 未取得任何实机接入、部署、飞行或控制授权。

## 6. 全部 D0 文件变更

以下相对本地 C2-J 快照 0c929d3。可用 `git diff --name-status 0c929d3 HEAD` 核查。新增基线快照自身的文件可用 `git diff --name-status a74384f 0c929d3` 单独列出。

| 类型 | 文件 |
|---|---|
| 修改 | `src/eso_bringup/CMakeLists.txt`、`src/eso_bringup/launch/onboard.launch.py` |
| 修改 | `src/pregme_control/CMakeLists.txt`、`src/pregme_control/package.xml` |
| 修改 | `src/pregme_core/include/pregme_core/safety_gate.hpp`、`src/pregme_core/src/safety_gate.cpp`、`src/pregme_core/test/test_safety_gate.cpp` |
| 修改 | `tools/profile_hash.py`、`docs/parameter_dictionary.md`、`docs/uorb_contract.md` |
| 新增 | `config/px4_v118_shadow.yaml` |
| 新增 | `src/pregme_control/include/pregme_control/hardware_profile.hpp`、`src/pregme_control/include/pregme_control/hardware_observer.hpp` |
| 新增 | `src/pregme_control/src/hardware_main.cpp`、`src/pregme_control/src/hardware_profile.cpp`、`src/pregme_control/src/hardware_shadow.cpp` |
| 新增 | `src/pregme_control/test/test_hardware_observer.cpp`、`src/pregme_control/test/d0_audit.cpp` |
| 新增 | `tools/m9/d0_isolate.sh`、`tools/m9/d0_build.sh`、`tools/m9/d0_launch_check.py`、`tools/m9/d0_replay.py`、`tools/m9/run_d0.sh` |
| 新增 | `docs/m9_d0_shadow_report.md`、`docs/evidence/m9_d0/summary.json`、`docs/evidence/m9_d0/SHA256SUMS.txt` |
