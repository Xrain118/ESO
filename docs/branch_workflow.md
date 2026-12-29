# 研发与机载部署双分支

| 分支 | 内容 | 本机目录 |
|---|---|---|
| `codex/simple-quadcopter` | 全部研发源码、文档、测试、实验指标、日志摘要、离线工具 | `/home/ubuntu/ESO-simple-quadcopter` |
| `codex/onboard` | 四个 ROS 包的生产源码、消息、启动服务、机载默认配置、M9-E0 手动录包工具和部署说明 | `/home/ubuntu/ESO-onboard` |

`codex/onboard` 使用独立的精简提交历史并设为远端默认分支；原 `main` 保留。大型录包继续位于仓库外，完整索引、校验值与复算方法见 [归档存储](artifacts.md)。当前没有共享下载地址，GitHub 上可以查看研发资料，但不能直接下载尚未上传的原始录包。

M9-E0 开发时本机研发 worktree 实际在 `codex/m9-c1-a-dds`，本次同步已切回上表的 `codex/simple-quadcopter`。每次交付以当前 `git status -sb` 和 `git rev-parse HEAD` 为准。录包单独审核包可用 `python3 -m tools.flight_ops.bundle 新目录` 从工作树准备，保留修改状态及逐文件摘要，不改变正式 Git 导出规则。

## 开发与发布

在研发分支完成改动、测试并提交。导出工具从指定 Git 提交读取数据，不读取未提交源码；导出说明中会写入精确的研发提交 SHA。工具不提交、不推送、不修改分支指针。

```bash
cd /home/ubuntu/ESO-simple-quadcopter
# 首次导出要求目标目录不存在或为空
python3 tools/export_onboard.py /path/to/new-onboard --revision HEAD

# 后续更新要求目标是干净的 codex/onboard 检出
python3 tools/export_onboard.py /home/ubuntu/ESO-onboard --revision HEAD --update
```

在部署目录检查差异，使用独立 build/install/log 路径编译验证，通过后提交并普通推送 `codex/onboard`。同时推送对应研发提交，以便来源链接可以访问。不要把研发分支整体 merge 到部署分支，也不要强推覆盖历史。

导出范围固定在 `tools/export_onboard.py`：只包含四个包的生产源码、头文件、消息、启动与服务文件，以及 `onboard_default.yaml` 和 `px4_v118_readonly.yaml`（M9-C1 研发版本起）。M9-E0 起另按 [录包清单](../tools/flight_ops/files.txt) 逐文件导出四个可执行入口、录包配置、运行程序和运维工具。测试、合成数据和主机分析不在清单内。独立安装规则见 [install.py](../tools/flight_ops/install.py)，无需重编或替换封板控制二进制。录包配置同时随 `eso_bringup` 配置目录安装，服务实际读取自身版本中的副本。导出时默认关闭测试构建，安装配置只保留机载默认文件；研发构建逻辑和控制算法保持原样。增加机载包或硬件配置时，须同时更新导出白名单、部署 `.gitignore` 模板及安装规则，并验证干净检出构建。

[机载部署目录](../src/eso_bringup/deploy/)保留 M0 的 Agent、ESO 主单元、`eso-onboard.service.d/v118.conf` 及 UART0 DMA 设备树覆盖源码。`eso_bringup` 构建时将它们放入包的共享目录，不写入系统服务或启动分区。`v118.conf` 需保留封板原件的行尾，校验依据见[录包安装器](../tools/flight_ops/install.py)。

研发日志中的 `docs/evidence/` 文本记录、指标和图表可以提交；展开的 `log/`、构建产物和大型归档仍忽略。不要使用强制添加绕过大文件或部署白名单规则。

## 机载电脑取用

```bash
git clone --single-branch --depth 1 --branch codex/onboard https://github.com/Xrain118/ESO.git ~/ESO
```

后续在机载目录执行 `git pull --ff-only` 获取部署更新。完整编译、启动与参数入口见部署分支 README。这里的编译验证不代表目标硬件已经完成 HIL 或无桨验收。
