# 工程清理记录（2026-11-28）

用户要求整理有价值的仿真图像并清理过老、无用文件。精选图片见[仿真图像索引](../../simulation_gallery.md)。

| 项目 | 清理结果 |
|---|---:|
| 工程文件总量（清理前） | 8,927,954,574 bytes，约 8.31 GiB |
| 工程文件总量（清理后） | 1,544,587,403 bytes，约 1.44 GiB |
| 净减少 | 7,383,367,171 bytes，约 6.88 GiB，82.7% |
| 保留可恢复的原日志文件 | 7,551 个 |
| 新增去重日志压缩包 | 262,249,639 bytes，约 250 MiB |

体积为脚本执行时的 `du -sb` 文件目录统计，后续新增本说明等小文件会略增。此处不等同于 Windows 上 WSL 虚拟磁盘文件的物理缩减量；本轮未操作虚拟磁盘。

## 删除内容

- `log/` 中的展开记录、重复模型和解包回放副本：所有普通文件先逐字节 SHA-256 比对。已有验收归档中的内容直接引用已有归档；其它内容按 SHA-256 去重后保存到 `unique-log-content.tar.gz`，再解包校验，之后才删除展开目录。
- `build/` 和 `install/`：可重新生成的构建及安装产物。阶段 6 的节点／固件二进制已有独立验收归档。
- `.pytest_cache/` 和 Python `__pycache__/`：可重新生成的测试与解释器缓存。

所有已有源码、配置、测试、图片、报告和验收归档保留。删除目录不含 Git 跟踪文件；清理前后逐项校验了已跟踪文件哈希，以及所有被引用证据压缩包哈希。没有按“失败试验”来筛掉证据。

目录内的符号链接只记录原链接文本，不跟随，不删除链接指向的外部 PX4 目录。恢复脚本只恢复普通文件；旧的指向 `/tmp` 的运行时链接不自动恢复。

## 以后如何运行

下次仿真前需要重新构建工作区。在 WSL 的工程根目录运行：

```bash
source /opt/ros/humble/setup.bash
source ~/px4_ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 colcon build --base-paths src
source install/setup.bash
```

既有报告的归档证据链接仍有效。引用旧 `log/...` 展开目录的调试命令，需先恢复相应目录，或直接使用报告提供的归档回放入口。示例：

```bash
python3 docs/maintenance/cleanup_20261128/restore_logs.py \
  --prefix log/stage6_20261128_final/t13 \
  --destination /tmp/pregme-restored
```

文件将恢复到 `/tmp/pregme-restored/log/stage6_20261128_final/t13/...`；恢复时逐个校验 SHA-256，拒绝覆盖已有文件。支持缩小前缀到某场试验或某个文件。

## 审计与验证

- [完整恢复清单](manifest.json)：原路径、字节数、SHA-256、归档文件和归档内路径。
- [执行结果](result.json)：实际删除目录及体积变化。
- [恢复与阶段 6 证据校验](verification.json)：分别从原证据包与新增去重包恢复 DDS 数据库，并校验阶段 6 索引中的 88 份证据。
- [恢复入口](restore_logs.py)。

`unique-log-content.tar.gz` 只包含独有内容块，不能单独恢复整个旧目录；须同时保留 `manifest.json` 及其引用的 `docs/evidence/` 压缩包。`compact_logs.py` 是本次清理审计脚本，不应再次运行清理。
