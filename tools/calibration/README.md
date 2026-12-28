# M9-D1 主机离线标定

运行目录为 WSL 的 `/home/ubuntu/ESO-simple-quadcopter`。全程使用文件输入，输出只能写在本工作区的 `output/` 下，目录已存在即退出。没有串口、远程连接、部署、飞控写入或控制功能。不要把本目录和依赖放入板端包。

[数据字典与算法](formats.md) · [交付结果和待测清单](../../docs/m9_d1_calibration_report.md) · [明确标记的合成输入](fixtures/quad.json)

## 本机复现

本次已在独立输出树安装 xlrd、rosbags、NumPy 等，pyulog、PyYAML 和 pytest 沿用主机现有包。以下命令每次创建新目录。首次迁移到其他主机时可在专用虚拟环境内用 `python3 -m pip install -r tools/calibration/requirements.txt`。该命令仅用于主机准备。运行期间无需联网。

```bash
cd /home/ubuntu/ESO-simple-quadcopter
export PYTHONPATH="$PWD/output/m9-d1/deps"
R=$(mktemp -d "$PWD/output/d1.XXXXXXXX")
python3 -B -m tools.calibration --out "$R/blank" run
python3 -B -m tools.calibration --out "$R/quad" solve tools/calibration/fixtures/quad.json
python3 -B -m tools.calibration --out "$R/check" test
```

- `run` 只读导入桌面 BIFF8 表，执行独立物理分析、封板审计和 D0 回读。检查 `completeness.md`、`missing.csv`、`audit.md`、`state.json` 与 `validation.json`。出现导入错误时保留原始证据和审计，停止推导。模板未填时为 INCOMPLETE。部分数据为 DRAFT。两个状态均只复制原样未标定模板。
- `solve` 读取 SI 分析 JSON。示例是质量 1.6 kg 的人工 X 架，含四个带误差范围的部件、14 V 和 16 V 两组静态曲线。核对 `analysis.json` 的质心、惯量、拟合区间、悬停力平衡与局部雅可比，再看 `curve*.csv`、`curve*.svg`、`estimates.json`。此命令不会输出运行 YAML。
- `test` 将 pytest 输出保存在 `tests.txt`，逐例证据在 `cases/`。需要本机空表、D0、PX4 和历史归档。归档按固定成员名读入新的测试目录，核对哈希。只跑不依赖历史压缩包的测试可用 `python3 -B -m pytest -p no:cacheprovider tools/calibration/tests/test_d1.py --basetemp "$R/unit"`，其中 unit 须为全新路径。
- 输出的 `manifest.json` 以相对路径记录本次文件 SHA-256，跳过 oracle 编译树。D0 的硬件摘要单独核对。没有 manifest 的中断运行不能用作已通过证据。

## 分步使用

```bash
python3 -B -m tools.calibration --out "$R/input" import
python3 -B -m tools.calibration --out "$R/seal" audit
python3 -B -m tools.calibration --out "$R/draft" profile DRAFT
python3 -B -m tools.calibration --out "$R/si" log test/pregme/data/position_eso_v1.csv --x500
python3 -B -m tools.calibration --out "$R/t10" log output/m9-d1/history/dds \
    --x500 --window 42964000 54964000 --motor-tau-s 0.0125 0.025
```

T10 示例用本次解出的历史副本。窗口来自 phases.csv 的 hover 至 excitation，时间常数来自 x500 模型上升和下降值，采用等效一阶近似。其他日志不要自动沿用这些选项。

有真实记录后，按以下顺序处理。命令中的路径变量代表本地文件，不能用合成例子代填。

1. 在原表之外准备逐字段来源和误差 JSON、坐标基准说明、CAD 或部件模型及动力工况。可先用 `import --book "$BOOK" --evidence "$META"` 核对输入。原件不会被写入。完整组合用 `run --book "$BOOK" --evidence "$META" --model "$MODEL"`。子命令前均需加 `python3 -B -m tools.calibration --out "$R/一个全新子目录"`。
2. 核对质心与电机坐标、惯量、分母、快照差异和不确定度。称重、实际电调端点、机械功率和记录日期须来自同一构型。检查 14 V 示例可看到不同电压使用相同 h 时存在失衡警告。
3. 根据 D0 的 `config/px4_v118_shadow.yaml` 与输出 `required.json` 整理已复核的独立 P1 测量包。实测记录齐全才使用 `profile SHADOW_READY --packet "$PACKET"`。取得同一摘要的独立软件复核记录后可用 `profile VALIDATED --packet "$PACKET"`。状态只写旁车文件。两者均保持 Mode 0、输出关闭、仿真时钟关闭。没有实机验收授权含义。
4. 对已有归档可用 `log "$LOG" --profile "$P1" --window 采样起点微秒 采样终点微秒`。可选 `--filter-s` 和 `--motor-tau-s 上升秒 下降秒`。测试身份需要另加 `--synthetic`。历史 x500 专用开关只存在于日志命令。各时钟域分开分析，禁止直接拼接 bag 和 ULog 的时间戳。
5. 查阅 `log.md`、`log.json`、`pairs.csv`、`status_delta.csv`、`allocator.csv`、`motors.csv`、`residual.csv`、`voltage.csv`、频谱 CSV 和 SVG。空 CSV、null、不可辨识或无对照均不能作为零误差。

## 软件边界

- 解释器为 Python 3.10。D0 默认 `~/ESO-m9-d0`，可在子命令前以 `--d0` 指向同版本源码。只读导入该树的 `tools/profile_hash.py`。C++ 探针直接编译 D0 的 hardware_profile.cpp、shadow_observer.cpp、known_input.cpp 和 eso.cpp。需 ROS 2 Humble、ament、Eigen、OpenSSL、nlohmann-json、CMake、g++ 及 D0 的消息环境。沿用原 `d0_isolate.sh 118` 在新 net、IPC 和私有共享内存中运行，只有 lo。隔离或校验失败直接退出，不提供跳过校验的命令。
- PX4 默认 `~/PX4-Autopilot-v1.18.0-hil`，读取现有 `build/cuav_fmu-v6x_default` 头文件和分配器源码。在输出树生成主机矩阵计算程序。没有固件构建或板端执行。快照默认采用指定封板 JSON，可在子命令前用 `--snapshot` 指向相同格式的只读副本。
- 归档测试使用 `~/ESO-artifacts/simple-quadcopter-20261130/docs/evidence` 的 T10 和 G5 v2。消息定义取自 `~/px4_ros2_ws_v118/src/px4_msgs/msg`、D0 的 `src/eso_interfaces/msg`，x500 历史消息取自 `~/px4_ros2_ws/src/px4_msgs/msg`。仅读文件，不运行 ros2 bag play。


## M9-D1.1 复核

[加固报告](../../docs/m9_d1_1_hardening_report.md) · [误差字段](formats.md#d11-误差传播)

在上述主机环境和全新 R 目录下运行。

```bash
python3 -B -m tools.calibration --out "$R/trace" trace-t10
python3 -B -m tools.calibration --out "$R/uncertainty" solve tools/calibration/fixtures/quad.json \
    --errors tools/calibration/fixtures/quad_errors.json
python3 -B -m tools.calibration --out "$R/regression" test
```

`trace-t10` 专用于已归档的 T10。先核对原始 tar.gz 和 D1 复算文件摘要，任一不符时停止沿用历史结论。读取目录、消息版本和 C++ 依赖同上。输出 `trace.md`、`trace.json`、`mismatches.csv` 和 `unmatched_gyro.csv`。普通 log 命令也会给出 `resets.csv` 与 `status_unmatched.csv`，分别用于追溯历史清空和未对照的有效状态。

`solve` 和 `run` 会生成 `uncertainty.json`。误差半宽只作为离线分析依据。示例的误差文件带有合成身份，不要用于实机。若需从表内计算，仍用 `run --evidence "$META" --model "$MODEL"`。校验失败后换一个新输出目录再运行，保留原始失败证据。


## M9-D2 参数敏感性

[结果与测量优先级](../../docs/m9_d2_sensitivity_report.md) · [输出字段与单位](formats.md#m9-d2)

在上面的主机环境中运行。需要 g++、Eigen3、D0 源码、T10 原始归档和 D1.1 配对目录。默认读取本机 `output/m9-d1.1/delivery/trace`，不依赖 Excel 是否填写。若没有该目录，先用 `trace-t10` 在全新目录重建，再传入 `sensitivity --trace "$R/trace"`。

```bash
cd /home/ubuntu/ESO-simple-quadcopter
export PYTHONPATH="$PWD/output/m9-d1/deps" OPENBLAS_NUM_THREADS=1
R=$(mktemp -d "$PWD/output/d2.XXXXXXXX")
python3 -B -m tools.calibration --out "$R/study" sensitivity
python3 -B -m tools.calibration --out "$R/regression" test
```

先看 `report.md` 和 `ranking_5pct.csv` 的 excitation 窗口，再按通道、阶段和偏差在 `sweep.csv` 查方向与峰值。运行会在新目录编译仅供本次进程使用的 D0 数值回放库，不启动 ROS 节点。输入摘要或基线复算不符时停止。没有实机写入、模式切换、正式 YAML 或飞行放行功能。
