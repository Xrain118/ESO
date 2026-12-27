# 三元矢量飞行器 PreGME · M0 基线冻结与 G0 验收

**G0 通过。** 2026-12-27 在 WSL Ubuntu 完成两轮独立构建、接口核验和回归。判定范围为 [Tri M0 启动指令](tri_m0_start.md) 规定的基线。**Tri SITL 未启动**，缺少专用 POSIX 机型和匹配模型。尚无运行时选择分配器、八路实时收数、原生定点或影子飞行证据。本次止于 G0，未进入 M1。

| 必需项 | 判定依据 |
|---|---|
| 现场保护 | 五库原有文件、权限、删除项、未跟踪清单、逻辑暂存区和子模块一致。Tri 根索引的物理缓存变化见第 1 节 |
| 输入可还原 | 实测提交、递归 Git 对象、工作区覆盖层和排除清单齐备。每次重建核对 38,336 条 Tri 输入，未发现未解释差异 |
| 现有回归 | ESO、Dragonfly、v1.16.2 主机与历史补丁回归两轮通过。Tri 模式 0 和 1 的 ESO 飞控输入发布者均为 0 |
| 独立构建可复现 | 原版和五路增量版各干净编译两次，四次成功。同版代码段相同，ELF 差异逐字节定位 |
| 增量与静态契约 | 单个 YAML 正向、重复拒绝、逆向字节还原通过。三路原有、五路新增，八份消息及生成接口一致 |

运行根目录记为 `R`，下文未标明仓库的证据路径均相对该目录。步骤时间采用 UTC，机器所在时区为 UTC+8。数字步骤号对应 `logs/` 下同前缀的 `.log` 和 `.json`。

```text
/home/ubuntu/Dragonfly_work/tri-m0/20261227T133356Z-zRUHff
```

## 1. 现场与文件保护清单

按项目规划第 7、15 节和本轮启动指令，以现场为准。参照 `/home/ubuntu/ESO-simple-quadcopter/docs/baseline_manifest.md` 的归档流程，未引入四旋翼 v1.18 产物。历史 [M0 清单](baseline_manifest.md) 保留原件，SHA-256 为 `7d815dfcf4d7fd83e12d9deea6f546e57a383659047ed579cac4a487565d58e9`。

| 仓库与取证名 | 起点分支或标签 | 实测 HEAD | 文件记录与原有差异 |
|---|---|---|---|
| `/home/ubuntu/ESO` · `eso` | `codex/dragonfly-pregme-migration`，领先 2 | `1e236e0fa2a8415cbc2f8657a1ab93b385e66e7e` | 131 项，26 改、10 未跟踪，另有 1 个仅状态标记 |
| `/home/ubuntu/Dragonfly` · `dragonfly` | `codex/dragonfly-roll300`，领先 2 | `d1efd85850708d1c9d3092c280ab06d0268ae256` | 114 项，11 改、2 删、10 未跟踪，另有 2 项磁盘权限差异 |
| `/home/ubuntu/PX4-Autopilot` · `frd` | 游离，`v1.16.2` | `54f0455ffcd755534539a7cf33a09a20bf71d29d` | 38,404 项，14 改、6 未跟踪，35 个递归子模块 |
| `/mnt/e/subjects/PX4-Autopilot-Tri` · `tri` | `tri-restore`，`v1.16.0` | `6ea3539157ca358c70a515878b77077af7d4611d` | 38,456 项，根仓库 26 改、60 未跟踪，35 个递归子模块。另有 66 个链接类型差异 |
| `/home/ubuntu/px4_ros2_ws/src/px4_msgs` · `msgs` | 游离，`v1.16.2` | `392e831c1f659429ca83902e66820d7094591410` | 235 项，干净。另存安装目录的消息清单 |

五库及全部递归子模块均无已暂存差异。两棵 PX4 的子模块 HEAD 逐层等于父仓库 gitlink。`before/<取证名>/` 保存 `head`、`branch`、`describe`、`core`、`raw.status`、`changes.status`、`index.z`、`index.sha`、`index.patch`、`work.patch`、`others.z`、`submodules`、`modules.json` 及递归记录。`files.tsv` 和 `delta.tsv` 包含相对路径、Git 模式与对象、磁盘权限、状态、大小、SHA-256、实际 blob 和副本模式。完整性比较使用内容和模式，未用 Git 状态行数替代。

| 保护类别 | 逐项记录与处置 |
|---|---|
| 用户改动 | `protection/changes.tsv` 共 236 项，逐项列明类别、原因、摘要与去向。ESO 的配置、源码、测试、文档、补丁、`AGENTS.md`、启动指令和快捷方式均保留。`.gitignore` 报 `M`，索引与磁盘 blob 同为 `5a34ba084d09cd3516706f4e30c24a91052db11e`，不改写。`.lnk` 不入构建 |
| 用户改动 | Dragonfly 的平台拆分、脚本、配置、文档、仿真包和历史补丁删除全部保留。两份主机测试文件在磁盘为 `0777`，按原状取证。FRD 的 `src/templates/template_module/template_module.h` 空行变为 `·`，来源未明，保留在回归副本 |
| 现有功能 | Tri 的 46 个源码变化和 FRD 的 19 个分支功能变化受同等保护。仅在独立副本做构建或补丁试验。`protection/numstat.tsv` 逐文件列出已跟踪差异，`57-diff-check` 在副本反向检查并重新导出两棵 PX4 的已采用差异 |
| 可由本任务修改 | 仅新增 `ESO/docs/tri_m0_baseline_manifest.md`。所有脚本、失败尝试、构建及测试证据在 `R` 内。未提交其他文件，未推送 |

**原仓库复核。** `01–02` 取初态，`48–49` 取 `after/`，独立回归复测后 `58–59` 取 `verified/`，均在新增报告前完成。`logs/52-state-diff.log` 和 `logs/60-summary.log` 证明五库文件清单、补丁、分支、HEAD、未跟踪路径及暂存条目与初态一致，后两次快照全同。

唯一物理元数据差异是 Tri 根 `.git/index` 的 SHA-256 从 `60d2977127015f03d18827d046e5770a1383dc61dc060da8cb6085cac52e50c6` 变为 `6690d0a9d25a350a99c22c2f373ca59c84cfc8e1c94959a122ee962f50d9d37f`。更新时间落在首次 `git diff` 期间。用隔离索引及 `strace` 复现 Git 2.34.1 在 `GIT_OPTIONAL_LOCKS=0` 下仍自动刷新过期 stat 缓存，`diff.autoRefreshIndex=false` 对照组无写入且差异输出相同。现场未回写旧索引。三次 `git ls-files --stage -z` 摘要均为 `5a449a590c501bafb47ea0600be1ec02cc0130b5ea9f3e17895dfc2e8c9e0555`，暂存差异均为空。详见 `index-experiment/`。

## 2. Tri 输入冻结与重建规则

`E:\subjects\PX4-Autopilot-Tri` 的 HEAD 与预期相同。仅检出标签会缺失三元位置环改动、机架和分配器。`before/tri/work.patch` 含 26 项，SHA-256 为 `191fdde4d43034b96e35265df67d02ed0ee5b1b110e88c42fdb94fa0a03ebc93`。采用的 25 项源码从独立副本重新导出后与原补丁对应部分逐字节相同。

- **权限。** 原盘 `core.filemode=true`，DrvFs 将普通文件显示为 `0777`。根状态有 12,176 个 `M`，其中 12,150 个仅权限投影，见 `protection/tri-mode-only.tsv`。另用命令级 `core.filemode=false` 和 `core.symlinks=false` 交叉核对，未改源仓库设置。副本已跟踪项按 Git 恢复 `0644/0755`。未跟踪的机架及 `.sh/.py` 取 `0755`，其余取 `0644`。
- **对象与覆盖层。** `frozen/{tri,frd}/objects/00.git…35.git` 分别保存两套独立 Git 镜像，无工作树硬链接和对象借用，已核验连通性。各轮在 WSL 新目录从本套镜像恢复索引、逐层 HEAD 和源文件，再按 `frozen/<取证名>/overlay/` 的实际字节覆盖。未跟踪项采用 21 个，其中 6 个机架及实现文件、15 个 `Tools/tri_vector/` 离线工具文件，工具仅随源归档。
- **链接。** 66 个 Git 链接在原盘为零字节普通文件，涉及 NuttX 1 个、Monocypher 手册 63 个和 pymavlink 2 个。保留现场实测值，仅在副本按各自 Git blob 恢复，逐个验证目标存在且留在副本内。`protection/tri-links.tsv` 记录原字节、对象、目标及目标文本摘要。
- **排除。** `protection/tri-excluded.tsv` 列出 81 个 `boards/*/extras` 固件资源和 39 个历史说明、参数及台架资料。已改 `boards/px4/fmu-v6x/extras/px4_io-v2_default.bin` 只在冻结差异中保全，不放进构建工作树。副本 `git status` 中相应的 81 个删除标记属于排除策略。旧 `build/` 和缓存不参与重建。随附 `build/px4_fmu-v6x_default/px4_fmu-v6x_default.px4` 只读摘要 `b89ccbf4031cb4ad052be1e4d516d4d50190e17027ece18d714311cc598ac46a`，与既有 A30 台架记录相符，未复制、刷写或核验机上固件。

`protection/tri-key.tsv` 保存 51 项关键文件完整路径、权限及摘要。下表列 SHA-256 前 16 位，同行顺序对应。

| 文件或注册点 | 状态与核对结果 | 摘要前缀 |
|---|---|---|
| `init.d/airframes/11002_tri_vector`、同目录 `CMakeLists.txt` | 未跟踪机架，注册表已改，硬件 ROMFS 可见 | `86fa59492f29065a`、`4c5cf21f8dbb465a` |
| `MulticopterPositionControl.cpp`、`PositionControl.cpp` | 已改，启动选择、NED 位置环与参考传递 | `7df05558f0fc42b3`、`2cad85b8fa3052ed` |
| `MulticopterRateControl.cpp` | 已改，原生推力和力矩发布 | `f7f565c15310b27d` |
| `ControlAllocator.cpp/.hpp`、`control_allocator/module.yaml` | 已改，分配选择、回代及元数据 | `03a400dd9137313c`、`3e8fcff530b686cb`、`8e6a4005b603a363` |
| `ControlAllocationTriVector.cpp/.hpp`、`TriVectorConfig.hpp` | 均未跟踪，三元分配、通道和尺度 | `c469b6093b289fc1`、`7c376ae5f1f4fd56`、`770b305c68d70475` |
| `ActuatorEffectivenessTriVector.hpp`，分配库与有效性目录的 `CMakeLists.txt` | 新增有效性头，两处构建注册已改 | `be79070391cd64e9`、`8adc0d9218b9f6a1`、`0f59060790fe63a0` |

### 工具与外部依赖

`logs/04-toolchain.log`、`logs/37-A-original-build.log` 记录 Ubuntu 22.04.1、WSL2 x86_64、内核 6.18.33.2、Git 2.34.1、GCC/G++ 11.4.0、CMake 3.22.1、Ninja 1.10.1、Make 4.3、Python 3.10.12、emPy 3.3.4、PyYAML 5.4.1、ROS 2 Humble、colcon-core 0.20.1、gz-sim 8.15.0。Agent 仅查版本 v2.4.3。ROS 测试关闭 Python 用户包，PX4 构建单独使用本机用户目录中的 kconfiglib 14.1.0 和 pyros-genmsg 0.5.8。

`scripts/make-px4.sh` 使用新环境、`GIT_ALLOW_PROTOCOL=file`、`CCACHE_DISABLE=1`、`PYTHONHASHSEED=0`、UTC、提交时间作为 `SOURCE_DATE_EPOCH`，以 `-ffile-prefix-map=<副本>=/px4` 固定编译路径。`make -j10 px4_sitl_default PX4_MAKE_ARGS=-j10` 生成 Ninja、RelWithDebInfo 构建。`compile_commands.json` 的工作目录均在各自副本内，Tri 编译命令无原盘、旧 FRD、Dragonfly 或回归树源码路径。

另有三项构建时拉取的上游依赖。`05-extras`、`19-opticalflow`、`frozen/aux/` 和 `A/audit-dds/deps.json` 保存来源、树记录与校验值。只从本地 Git 对象取匹配源码，未复用编译缓存或目标库。

| 依赖 | 固定提交 | 选择依据 |
|---|---|---|
| Micro-CDR | `3d1b17703c7cf4f22def2910bc845bdb5152d7b5` | 本机 Agent 依赖库的 `v2.0.1` |
| PX4-OpticalFlow | `8758bd5567aadf2f8ab5deee97701d2c495d0756` | GZ 构建请求 `master`，固定各自 `07.git` 的同一快照，保留原递归子模块检出 |
| klt_feature_tracker | `a2733b54f17b571dd958be498b57479a4104d8cd` | 由上述 OpticalFlow 的 gitlink 指定，从本机旧编译目录内第三方子库提取 Git 对象 |

## 3. 现有回归与历史分支

第一轮在 `regression/`，第二轮 `host-B/regression/` 从空目录只复制冻结输入及脚本，`logs/53-repeat-host.log` 用时 290.092 s。两轮的 ESO、Dragonfly、FRD 输入清单和三组补丁各阶段摘要相同，测试名称、计数和结果一致。下表时间为首轮封装步骤耗时，完整命令见 `steps.tsv`。

| 项目 | 两轮各自结果 | 首轮用时与证据 |
|---|---|---|
| ESO 构建、启动描述 | 自建 `eso_interfaces`、`pregme_core`、`pregme_control`、`eso_bringup`，`--show-args` 通过 | 36.504 s、0.831 s，`08–09` |
| ESO colcon | 86 项，错误、失败、跳过均为 0。CTest 核心 6/6、控制 9/9 | 26.865 s，`10-test-colcon`、`11-eso-results` |
| ESO 离线 | pytest 145 通过，另核对 Dragonfly 分配 7 个工况，奇异工况正确报告残差未定义 | 30.193 s、0.427 s，`12–13` |
| FRD v1.16.2 现场副本 | SITL 构建通过，矢量 9/9、原生位置环 16/16 | 35.550 s、2.498 s、2.797 s，`20–23`、`27–28` |
| Dragonfly | `dragonfly_arm`、`dragonfly_flight`、`dragonfly_pregme_sim` 三包构建通过，colcon 113 项，错误、失败、跳过均为 0 | 17.162 s、14.110 s，`24–26` |
| 旧 roll300 副本 | SITL 构建通过，Python 7/7、矢量 9/9、roll300 8/8 | 36.328 s、2.011 s、2.639 s、2.741 s，`30–33` |

colcon 数值采用 `test-result --verbose` 的汇总口径，不与内部 CTest 或单元用例重复相加。`tri_dds_readonly`、`test_shadow_tri`、`source_contract`、`config_contract` 在首轮分别实际运行 18.71、1.41、0.04、0.06 s。两轮 `ESO/build/pregme_control/Testing/*/Test.xml` 均标记通过。`scripts/summary.py` 另查两轮 xUnit、状态与图记录。

ROS 使用 `ROS_LOCALHOST_ONLY=1`。ESO 先加载 Humble，再加载 `/home/ubuntu/px4_ros2_ws/install/setup.bash`。独立的 `--symlink-install`、日志、ROS_HOME 和测试域保存在各自运行目录。Dragonfly 另加载 `gz_ros2_control_ws` 和隔离 ESO 安装。`protection/install-links.json` 核对每轮 186 个 ESO 和 151 个 Dragonfly 安装链接，外部目标只有三种 Humble 环境脚本，无跨仓库源码链接。

### v1.16.2 补丁回归与原有偏差

`logs/29-df-patches.log` 及 `regression/{split,historical,roll300}.patches.json` 保存逐个补丁的 SHA-256、路径、权限、返回码与逆序还原结果。三条链都经正向检查、应用、重复拒绝和逆序字节还原。只在 Roll 副本重新应用第三条链供主机回归。

1. 现行 `platform/px4/common` 加 `platform/px4/sitl` 涉及 19 个路径，与 FRD 现场副本完全一致，原应用脚本识别两者已应用。
2. 已删除的 `px4_v1.16.2_vector.patch`、`px4_mag_enu.patch` 从 Dragonfly `8a272e61b05e95f82e57468e46fb77cfe6c01432` 提取，均与当前 HEAD 对应对象相同，未恢复到用户工作树。再叠加 ESO 的 v1.16.2 角速度补丁，核对 19 个路径。历史矢量补丁 SHA-256 为 `b229800a3c44aea98e6e8bbec7b67084d3643057a92928aa8012e6d26bf016f3`。
3. 历史矢量、磁场、roll300 与 roll300 DDS 增量覆盖 24 个路径。未对 Tri 调用 `roll300.sh` 或应用任何 FRD 补丁。

旧 `native_manifest.json` 21 项中 19 项与 FRD 现场一致。现场 `dragonfly_params.c` 末尾少一个空行，补一个 LF 后恰好匹配历史摘要。`dds_topics.yaml` 已启用角速度，第二条链完成后仅余参数文件换行差异。另有第 1 节所列模板字符改动。均作为既存差异保留。

## 4. Tri 独立 SITL 构建与复现

`A/original` 先保留现场版构建。随后在 ESO 根目录执行指定验证，`logs/38-verify-tri.json` 记录实参及目录，返回 0。`A/dds` 从相同冻结输入另起空树，只在此副本加五路增量。`scripts/reproduce.sh B` 从新目录重做两种构建，耗时 120.775 s。每次编译前检查无旧 `build/`，编译后复核全部源输入。

| 目录 | 步骤日志（`logs/`） | 构建耗时 | `build/px4_sitl_default/bin/px4` 原始 SHA-256 |
|---|---|---:|---|
| `A/original` | `37-A-original-build.log` | 34.200 s | `35b0f7d5368ffda337ec644debecee6bfc7e4c8774bb330069c67dd99af49eef` |
| `B/original` | `B-original-build.log` | 35.741 s | `80b274e095d8240e4764065c6088cb85352b2ca65755829008b3f01f43a2622a` |
| `A/dds` | `41-A-dds-build.log` | 36.399 s | `ad57a6a8dff9d604bdbf705e2a9475a035b5ae3727768551ada4f3264257ac2a` |
| `B/dds` | `B-dds-build.log` | 36.888 s | `57cf8b7e83c5af136b911a3a616b8c1b9c1179d5460eee8c4e4bbb5a821d780e` |

| 两轮均一致的对象 | 原版 SHA-256 | 五路增量版 SHA-256 |
|---|---|---|
| 路径、模式与内容清单 | `369e8d9fdcc1990bdf32f2ee44eeafc79e1838981d54c19545219fb71c087d59` | `a6b7a3113d1d7521059096a41b4b8f7b21fff38648c776b9ee21d4978f3f6293` |
| `dds_topics.yaml` | `8b2999386e0d8a384fdf014106273c3cf8fa310c98746148e3f205c9b5ffb7fe` | `b980e52f8a28caa5af9455d8124ec84e83f2e7ad8727344d23dabdb7acc123a1` |
| 生成的 `dds_topics.h` | `e5372f75bf6ba2fdad015af41ffb1b94e05de9d67195b53d07bd8ab7ff019d06` | `91b594a4993d914eec80b1523aed622cdf8a38421291cbbf356235592c06a004` |
| ELF `.text` | `244bf0a0cec572d6ea0027500d333f157632dd38d55a073440defa3420427fa2` | `2b8c551ffeedd26bcd8c4d5eb54cb9ec9b75161f85f98b3e0cdabf4b3260933f` |

**可复现性边界。** `logs/51-compare-B.log` 和 `B/comparison.json` 给出逐字节偏移。两组同版 ELF 各差 24 字节，其中 GNU build-id 占 20 字节，`external/Install/lib`、`etc`、`rootfs`、`test_data` 的绝对路径各差一个目录字母。仅在内存屏蔽这两项后全文件一致，原始二进制保留。每组 1,090 个 `.o/.a` 中 1,089 个直接相同，唯一差异 `main.cpp.o` 仅含后三处路径。八个 uORB 消息头的差异只在自动生成注释中的源路径。两轮编译参数、链接命令和发送表也已对照目录前缀核验。复现结论不包含跨目录 ELF 原始哈希相同的承诺。

**编译和链接。** `{A,B}/audit-{original,dds}/` 含 `artifacts.json`、`allocation.json`、`allocation-archive.txt`、`link.txt`、`nm.txt`、`strings.txt`、`elf.txt`、`ninja-commands.txt` 和依赖清单。板级配置已启用位置、姿态、速率、分配器、uXRCE-DDS、EKF2、Commander、传感器和 GZ Bridge。归档内有 `ControlAllocationTriVector.cpp.o`，最终 x86-64 ELF 有 `ControlAllocationTriVector::allocate`、`getAllocatedControl`、`ActuatorEffectivenessTriVector`、`PositionControl::updateAuxiliaryRoll`、`UxrceddsClient::run` 和 `Method: Tri-vector`，未发现 `ControlAllocationDragonfly`。四次 `libControlAllocation.a` 均为 `29604d93cbe7596fac39a272b61d01c2b2f0bd541622844012554e8c0cc99af6`。版本头记录提交和 `tri-restore`，需与覆盖层摘要一起识别实际版本。

## 5. 八路 uORB、DDS 和分配契约

`patches/px4-v1.16.0-tri-eso-dds.patch` 的 SHA-256 为 `8e0cb21483f27e58d61ccbcc9322ab77c487fdc056048749f7ffb4799b0f20e3`。`40-A-dds-patch`、`B-patch` 仅改 `src/modules/uxrce_dds_client/dds_topics.yaml`，依次通过正向检查、应用、重复检查拒绝（预期返回 1）、反向检查、按字节还原、重新应用。总发布表 24 → 29，ESO 所需为 3 → 8。原发布、订阅和其他 YAML 内容保持相同。新增五个序列化头。关键产物中，另有发送表头、DDS 客户端目标和静态库、最终 ELF 随增量改变。

下表按无命名空间的 ROS 2 路径列出，DDS 线名为 `rt` 加该完整路径。版本列同时给出裸 CDR 样本字节数。`0*` 表示消息没有显式版本常量，生成代码回落到 0。排序字段 `S` 为 `timestamp_sample`，`T` 为 `timestamp`，单位均为 µs。发布者为 Tri 多旋翼原生 POSCTL 链路的代码归属，尚未动态观测。

| 来源与 uORB | ROS 2 主题 | 消息类型（`px4_msgs/msg`）与版本 / B | 发布者 | 数据语义、单位 | 顺序 / 超时 |
|---|---|---|---|---|---|
| 原有 `vehicle_local_position` | `/fmu/out/vehicle_local_position` | `VehicleLocalPosition` 0 / 216 | EKF2 或 EKF2Selector | 本地 NED 位置 m、速度 m/s、加速度 m/s²、有效位和重置计数 | S / 200 ms |
| 原有 `vehicle_attitude` | `/fmu/out/vehicle_attitude` | `VehicleAttitude` 0 / 49 | EKF2 或 EKF2Selector | FRD → NED，Hamilton 单位四元数 `wxyz` 和重置计数 | S / 200 ms |
| 原有 `vehicle_status` | `/fmu/out/vehicle_status_v1` | `VehicleStatus` 1 / 80 | Commander | 解锁、导航模式、failsafe，枚举及布尔量 | T / 750 ms |
| 新增 `vehicle_angular_velocity` | `/fmu/out/vehicle_angular_velocity` | `VehicleAngularVelocity` 0 / 40 | sensors / VehicleAngularVelocity | FRD 角速度 rad/s | S / 200 ms |
| 新增 `control_allocator_status` | `/fmu/out/control_allocator_status` | `ControlAllocatorStatus` `0*` / 58 | ControlAllocator | 归一化 NED 推力残差、FRD 力矩残差、达成标志、饱和及故障掩码 | T / 250 ms |
| 新增 `vehicle_local_position_setpoint` | `/fmu/out/vehicle_local_position_setpoint` | `VehicleLocalPositionSetpoint` `0*` / 64 | mc_pos_control | NED 位置 m、速度 m/s、加速度 m/s²、归一化推力、偏航 rad 和偏航速率 rad/s | T / 200 ms |
| 新增 `vehicle_thrust_setpoint` | `/fmu/out/vehicle_thrust_setpoint` | `VehicleThrustSetpoint` `0*` / 28 | mc_rate_control | Tri 归一化 NED 推力，指令尺度 24.5 m/s² | S / 200 ms |
| 新增 `vehicle_torque_setpoint` | `/fmu/out/vehicle_torque_setpoint` | `VehicleTorqueSetpoint` `0*` / 28 | mc_rate_control | 归一化 FRD 力矩，三轴尺度 38、38、25 N·m | S / 200 ms |

**静态证据。** 八份 Tri `.msg` 与冻结的消息源码、已安装的 `px4_msgs` 和 ESO 构建摘要逐字节匹配。`{A,B}/audit-{original,dds}/eight.json` 列出完整摘要和版本。按 ESO 构建顺序拼接八个十六进制摘要所得 SHA-256 为 `c24eb99a6bfcb0cf7319222482092c33a0e862fd1764bd0fd49142fc1c18dba0`，匹配 v1.16 分支。`{A,B}/check-{original,dds}/table.tsv` 从各自生成的发送表取得 uORB、YAML 基名、版本、线名、DDS 类型及长度。`vehicle_status` 的 YAML 基名不加后缀，`generate_topic_name` 以版本 1 生成 `rt/fmu/out/vehicle_status_v1`。`scripts/table.cpp` 采用该次 PX4 编译选项、生成头与库，在零时间偏移下序列化测试字段。`scripts/table.py` 补小端 CDR 封装后由已安装 ROS 类型反序列化，原版三路和增量版八路全部通过。记录见 `42–44`、`B-table-*`、`B-audit` 与 `{A,B}/check-{original,dds}/cdr/`。全过程未为该检查建立飞控会话。

**时间与有效性。** 两种 Tri 模式均要求 `tri_vector_ned_v1`、`POSCTL` 和八路有效，订阅使用 `SensorDataQoS`。顺序按 PX4 消息时间，桥接可能应用时钟偏移。陈旧判定用进程稳态接收时间，重复样本不续期，倒退丢弃，状态时间倒退触发纪元重建。EKF 位置、速度、姿态重置另行判定。模式 1 还要求仿真时钟与位置样本配对。500 ms 的 Commander 周期条件、5 ms 的分配状态限频及生成代码的 10 ms uORB 轮询间隔均属源码条件，实际到达频率与抖动待测。

**坐标与所有权。** 行号与源码摘要见 `A/interface/lines.txt` 和 `B/interface/lines.txt`，与 [PX4 接口约定](px4_interface.md) 逐项核对。

- `TriVectorConfig.hpp` 通过启动时的 `CA_AIRFRAME` 选分支。`PositionControl.cpp` 第 225–232、294–304 行生成 NED 推力并复制到设定值，姿态环沿用 `thrust_body` 字段，角速率环第 234–270 行发布推力和力矩，二者均用角速度样本时间。通用推力消息的机体系注释无法识别 Tri 特例。ESO 在 NED 中将正 Z 推力截为零后按尺度并入重力，不重复旋转。`TriInput` 保存 NED 推力及残差，`PregmeStatus` 的 FRD 推力字段保持 `NaN`。
- `ControlAllocator.cpp` 第 405–432 行以力矩更新触发分配并取最新推力，控制量顺序为 FRD 力矩在前、NED 推力在后。`ControlAllocationTriVector.cpp` 第 71–143 行将指令转入机体计算并将合力回代至 NED。分配状态使用指令减去限幅后的回代值，保持相应归一化坐标。回代值反映分配指令，实际执行效果尚待测量。
- PX4 独占六电机与六倾转舵机的分配和发布。三组电机按相邻两台成对，舵机依次为 α1、α2、α3、β1、β2、β3，α3 已反向。`actuators.json` 中 `CA_AIRFRAME==16` 对应 `Tri-vector`、6 motor、6 servo。分配器的 8 kg、0.81 m 和单桨 37 N 为实现常量，不能作实机测量值。倾转介入阈值按源码 3.0 m/s² 记录，早期说明中的 2.0 不采用。

## 6. 只读运行边界与 SITL 缺口

### 已验证的主机行为

原 `config/onboard_default.yaml` 保持 `mode: 0`、`enable_control_output: false`、`use_sim_time: false`，状态速率 50 Hz。测试用 `shadow_tri_vector.yaml` 仅启用带仿真时钟的位置影子，输出仍关闭。`pregme::algorithm_ready()` 仍为 false，`decision.publish_control && output.valid && !tri_ && !shadow_` 保持不变。未修改控制律、参数或门控。

两轮在本机 ROS 域 163 和 164 先确认测试图为空，再用未解锁、POSCTL 的合成八路输入测试。按 `/pregme_control` 节点枚举全部发布者，并独立监视预留控制话题。证据为 `logs/35-graph-{0,1}.log` 和 `host-B/logs/graph-{0,1}.log`。

| 模式 | 节点订阅 | 每个阶段的 `/fmu/in/*` 发布者 | 三路预留控制消息计数 | 观测结果 |
|---|---|---:|---|---|
| 0 原生 | 八路 PX4 输出 | 0 | 0 / 0 / 0 | 两路 ESO 样本时间均为 0 |
| 1 只读位置影子 | 八路 PX4 输出和 `/clock` | 0 | 0 / 0 / 0 | 有效时位置更新，姿态样本时间始终为 0 |

业务发布者只有 `/eso/pregme/status`、`/eso/pregme/safety_event`、`/eso/pregme/tri_input`，另有 ROS 的 `/rosout` 和 `/parameter_events`。`10-eso-guard` 及复测在域 148、150 并行只读监视既有回归。原 FRD 拒绝测试含模式 2/3 请求，观测到这些请求均留在模式 0。Tri 域只请求 0/1，两轮各记录 617 条状态。所有观测状态均未进入主动模式，无输出许可。

### 未验证项与建议顺序

| 证据层次 | 本轮结论 | 后续所需证据 |
|---|---|---|
| Tri 代码已编译并进入 ELF | **通过** | 用本报告的输入和产物摘要标识版本 |
| SITL 启动和实际选中 `ControlAllocationTriVector` | **未验证，未启动** | 独立 POSIX 机型、匹配模型及启动日志。核对实际进程、机型、参数与 `control_allocator status` 的方法 |
| PX4 → Agent → ROS 八路实时接收 | **未验证** | 未解锁隔离会话的数据包、发布者、频率、最大间隔、配对偏差、重置和有效位 |
| 原生定点、位置影子飞行对照、HIL、台架及实机 | **未执行** | 另行批准分级验收，不计入 G0 |

1. **补齐启动入口。** `A/interface/entry.json`、`*.sha256` 和 `logs/45-A-trace.log` 记录 75 份 POSIX 入口目录源文件、73 份打包文件、31 个 GZ 模型及覆盖更广的 274 个仿真描述文件，均未匹配 Tri 标识，也未找到对应目标。硬件 `11002_tri_vector` 虽打包进 `etc/init.d/airframes`，POSIX `rcS` 第 56、216 行查找 `etc/init.d-posix/airframes`。未用硬件机架替代，未套用原 `40160_gz_dragonfly`。两版共用 `CA_AIRFRAME=16` 和相同消息，不能据此推断运行分配器。建议在 Dragonfly 另行维护专用机型、模型及版本化补丁，复核质量、惯量、舵轴、正负号和限幅，再做未解锁自检。
2. **分离仿真观测。** 原 FRD 流程使用 `DF_EN=1`、`CA_METHOD=3` 及旧桥接约定。Tri 缺原 `PX4_GZ_MAG_ENU` 开关，五路补丁也未添加旧仿真依赖的电机、舵机输出遥测。后续单列桥接与监测需求。硬件默认 `MPC_USE_HTE=0`、`MPC_THR_HOVER=0.32`、`TRI_ACC_XY_MAX=4.0` 仅作源文件记录。ESO 不接管执行器，不使用仿真真值参与控制或观测更新。
3. **验证移动与重锁。** 默认 `MPC_POS_MODE=4` 的 POSCTL 路径进入 ManualAcceleration。`StickAccelerationXY.cpp` 第 202–214 行在水平移动时可能解除位置锁定并将 X/Y 置为 `NaN`，`PositionControl.cpp` 第 285–286 行透传。消息允许未控制的状态为 `NaN`，ESO 的 `on_reference` 第 672–688 行要求全部参考有限。本轮以有限参考 → X/Y 均为 `NaN` 且 vx 为 0.2 m/s → 有限参考复现。两模式有效位 255 → 223 → 255，故障 0 → 2304（`FaultReference` 与 `FaultNonFinite`）→ 0，首轮影子位置时间 1,040,000 → 0 → 1,110,000 µs。真实移动时是否触发、持续时长及重锁行为未验证。建议将定点、起动、连续平移、停杆重锁和异常字段分别回放，区分未控制轴与损坏数据。此次没有放宽有限性检查。

## 7. 失败、修复与证据索引

| 原始步骤及退出码 | 定位与范围内处理 | 复测 |
|---|---|---|
| `18-frd-build`，2 | 文件协议隔离阻止 OpticalFlow 的 HTTPS 拉取。核对并固定第三方源码对象，在新 Base 树重建 | `19–23`，第二轮 `frd-build` |
| `22-frd-build`，2 | 构建脚本过早设置 Git 配置项数量，在编译前报缺键。先填三组键值，再声明数量 | `23-frd-build`，后续全部构建 |
| `34-graph-1`，1 | 附加检查误取模式 0 测试类的节点。初始化被中断时伴随 RCLError。改从影子测试的 `Test.io` 取节点 | `35-graph-0/1`，第二轮两域复测 |
| `50-compare-B`，1 | 初版比较器遗漏增量版特有的五个 uCDR 头。改为精确校验五个文件名及共同产物 | `51-compare-B` |
| `54-protect`，1 | 清单解析未处理带空格快捷方式的 Git 引号。解码后逐项对照 NUL 路径与实际清单 | `55-protect` |
| `56-diff-check`，1 | 初版假定安装链接全部留在副本中，实际另有 ament 环境钩子。仅认可逐一核对过的三条系统路径并记录摘要 | `57-diff-check` |

以上处理均限独立目录。补丁重复应用的预期拒绝单独断言，不计为失败。Tri 编译另有 CMake 的 PkgConfig 与 gazebo 包名开发警告，以及 Gazebo Classic 缺少 `spacecraft_dart` 模型的警告，均保留在原日志，未阻断目标构建。

`steps.tsv` 记录截至 `60-summary` 的 111 个步骤，含嵌套步骤，不宜累加计时。每条有 UTC 起止、工作目录、命令、退出码、耗时、合并日志路径及完整 SHA-256。对应 `logs/*.json` 保存参数数组，`host-B/logs/` 保存第二轮主机细节。`summary.json` 汇总用例、图、补丁复测和静态接口。下表为常用日志的 SHA-256 前 16 位。

| `logs/` 下的日志 | 摘要前缀 | `logs/` 下的日志 | 摘要前缀 |
|---|---|---|---|
| `10-test-colcon.log` | `be54fc2020c5de5e` | `12-eso-offline.log` | `55decd8adbe4db28` |
| `26-df-results.log` | `91805ee563eeceeb` | `29-df-patches.log` | `b82864ca2131dda6` |
| `35-graph-0.log` | `eaa440917ebbc48f` | `35-graph-1.log` | `ad21f9955d05994e` |
| `37-A-original-build.log` | `727866c71937ded3` | `41-A-dds-build.log` | `d91984a323f1b49d` |
| `38-verify-tri.log` | `0fb7be4e34ddf36e` | `40-A-dds-patch.log` | `9c952cd26b1be736` |
| `44-A-audit.log` | `14383970b53c29e5` | `45-A-trace.log` | `8399d2625b5f78bf` |
| `B-original-build.log` | `2a4a3ca389c65643` | `B-dds-build.log` | `d0b26b41b8a9d090` |
| `51-compare-B.log` | `e98c30fd921550c7` | `52-state-diff.log` | `5191e035e1cf0ee1` |
| `53-repeat-host.log` | `b3b48c2c5cb1fa77` | `60-summary.log` | `7b26353a8345864f` |

## 8. 在 WSL 复核与复建

这些命令在 Ubuntu 的 Bash 中运行。需要保留 `R`、同版系统工具链、既有 ROS 安装和 `px4_msgs`。原工作区含受保护的未提交文件，单独检出 ESO 的报告提交或 PX4 标签不能重现本基线。`INPUTS.sha256` 覆盖初态和冻结输入 2,419 个文件，`EVIDENCE.sha256` 覆盖 1,585 个关键文件，含脚本、原始日志、测试结果、比较清单、生成头及 ELF。对象文件另有四份逐项清单。`logs/61-archive.log` 与 `logs/62-check-archive.log` 记录封存和全量核验，均返回 0。

先核对清单本身，再核对清单所列文件。此步骤不启动 ROS 节点或 PX4。

```bash
set -euo pipefail
R=/home/ubuntu/Dragonfly_work/tri-m0/20261227T133356Z-zRUHff
cd "$R"
sha256sum -c <<'SHA256'
ea293349378280791169a439a417d28a7c4d33d641f210fffc737eb171c5a4d9  INPUTS.sha256
bf1b76ba1407307302a0d53d73352cae2efab7e0974a1018429eea7a2c733734  EVIDENCE.sha256
1d16954752b82c3fe7b69406f0a8943ccc6b9ad3afdf43e6844113e37f8133fc  steps.tsv
6abbb79f6ba1dbd88ece5e495a1e4ee211dfa5a86282e65aad1542e438424e84  summary.json
SHA256
scripts/check-archive.sh
```

现场仍在时可按本次步骤 38 只读核对。脚本在临时目录试补丁。若现场已变化，以冻结清单和独立复建结果追溯本次运行。

```bash
(
  cd /home/ubuntu/ESO
  export TMPDIR="$R/tmp" PYTHONDONTWRITEBYTECODE=1 GIT_OPTIONAL_LOCKS=0
  /usr/bin/python3 patches/verify_tri_dds.py /mnt/e/subjects/PX4-Autopilot-Tri
)
```

复建使用 `R` 内未占用的单个大写字母，例如 `C`。选其他字母时同步修改路径和日志名。脚本拒绝覆盖既有目录或日志。Tri 复建只用冻结的源码和增量，保留首轮 ESO 隔离安装用于离线反序列化。主机回归另建 `host-C`，需本机回环域 71、148、150、154、163、164 空闲，无飞控或 Agent 接入。两个流程互相独立。

```bash
cd "$R"
scripts/step reproduce-C scripts/reproduce.sh C
scripts/step compare-C scripts/compare.py C
scripts/step replay-host-C scripts/replay-regression.sh host-C
```

`scripts/ros.sh` 固定加载顺序并执行 `colcon build --symlink-install`、`colcon test`、`colcon test-result --verbose` 和 `/usr/bin/python3 -m pytest`。`scripts/assemble.py` 核对每条源路径，`scripts/tri-patch.py` 验证唯一增量，`scripts/audit.py` 与 `scripts/trace.py` 保存生成物、链接与接口证据，`scripts/compare.py` 对比两组同版输出。不要对原树执行这些构建或补丁操作。

**评审决定。** 按 G0 条件接受这份 Tri 基线。下一阶段建议优先明确 POSCTL 未控制轴的有效性、NED/FRD 字段语义及运行身份判据，另行安排 Dragonfly 侧专用 SITL 入口与模型。未完成对应运行验收前，保留默认只读配置。本次工作到此停止。
