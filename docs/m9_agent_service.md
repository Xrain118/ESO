# 鲁班猫 4 · Micro XRCE-DDS Agent 服务

适用台架为 CUAV V6X、PX4 v1.18、TELEM2 ↔ 鲁班猫 UART0_M2。服务名 `eso-xrce-agent.service`，与 `eso-onboard.service` 分开管理。[C2-I 时的单元](https://github.com/Xrain118/ESO/blob/63f62d23b5878d932a7cd56c26a90b959852dae6/src/eso_bringup/deploy/eso-xrce-agent.service)安装到 `/etc/systemd/system/`。本阶段保持无桨、飞控上锁、动力和执行器物理断开，ESO v1.18 只读 Mode 0、输出关闭。

> 下文保留 C2-I 的 921600 bit/s 调试记录。现用的 [M0 单元](../src/eso_bringup/deploy/eso-xrce-agent.service)为 1500000 bit/s，使用 UART0 DMA。当前配置见 [M0 封板记录](m9_c2_k_m0_seal.md)，请勿在封板机上执行下文的旧版命令。

## 操作约定

**桌面单步调试前，先停 Agent 并确认释放串口。** 主动 stop 不会触发本服务的故障恢复。若调试要跨越重启，改用 `sudo systemctl disable --now eso-xrce-agent.service`，记录变更。只 stop 时，下次开机仍按当前 enabled 状态启动。

```bash
sudo systemctl stop eso-xrce-agent.service
systemctl is-active eso-xrce-agent.service
pgrep -a -x MicroXRCEAgent
sudo fuser -v /dev/ttyS0
```

预期服务 inactive，后两项无占用。若仍有进程，核对 PID、用户、命令行和来源，不能抢占串口。仅在授权的独占调试窗、系统服务已停且硬件隔离时，用同版前台命令观察会话，结束后用 Ctrl+C 退出，再查串口。不要让同一串口同时运行两个 Agent。

```bash
ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 /home/cat/opt/micro-xrce-dds-agent-2.4.3/bin/MicroXRCEAgent serial --dev /dev/ttyS0 -b 921600 -v 4
```

**恢复开机通信或今后外场准备时，先核对版本，再 enable。** `enable` 只配置后续开机，`enable --now` 同时启动。外场前必须独立完成飞控、状态估计、输入新鲜度和控制准入验收。当前 C2-I 只验证通信，不能据此解锁或进入 Offboard。

```bash
systemctl --no-pager cat eso-xrce-agent.service eso-onboard.service
sha256sum /etc/systemd/system/eso-xrce-agent.service /etc/systemd/system/eso-onboard.service.d/v118.conf
sudo systemctl enable --now eso-xrce-agent.service
systemctl is-enabled eso-xrce-agent.service
systemctl is-active eso-xrce-agent.service
systemctl --no-pager show eso-xrce-agent.service -p MainPID -p NRestarts -p ExecStart -p DropInPaths -p Result
pgrep -a -x MicroXRCEAgent
sudo fuser -v /dev/ttyS0
sudo journalctl --no-pager -b -u eso-xrce-agent.service -o short-monotonic -n 40
```

1. 核对 MainPID、唯一 Agent 进程及串口唯一持有者三者相同。进程应属于 `cat`。若手动实例已存在，服务条件检查跳过启动，不能只看 `systemctl start` 的退出码。
2. 读取飞控 `uxrce_dds_client status` 的连接及对时状态。核对飞控域 95、仅本机配置、串口速率 921600、无流控。Agent 环境变量不替代飞控端域设置。按 [PX4 v1.18 桥接说明](https://docs.px4.io/v1.18/en/middleware/uxrce_dds)区分连接、对时和实际消息。
3. 分开检查 ROS 图、八路新数据、ESO 对应源戳、输入质量及安全事件。进程更替时，图里可能暂留旧端点。等图收敛为每路一个写端，再核对实际来源和连续回显。不能用重复启动清除旧端点。
4. 检查 `pregme_control` 仅一份，实际和请求模式均为 0，`enable_control_output=false`，无控制写端、指令、Offboard 准备或非零输出。故障 34 对应位置和分配器问题。即使 `input_valid=true`，当前版仍可能收到时戳递增的旧样本。

## 启动与排错边界

- `After=network.target` 约定启动顺序，串口还要等设备节点、用户权限和安装目录就绪。设备消失会停服。设备重新出现、检测到串口占用而跳过、进程正常退出、进程存活但链路断开等情况，均不能依赖 `Restart=on-failure` 自动恢复。
- 本机检查依赖 `/usr/bin/fuser` 和 `/usr/bin/pgrep`。占用检查未区分所有工具故障与空闲状态，检查和打开串口之间也有时间差。先确认这两个程序可用，使用有权限的 `fuser` 独立复核持有者。工具报错、状态不明确或 PID 不符时，先停服务再核查，禁止并行打开串口。
- 本次开机记录到一次 `XMLPARSER Error`，提示 `udp_localhost` 传输 ID 已存在。保留错误日志，核查参与者配置、实际写端标识和数据连续性。不要靠静音、换域或取消本机限制来掩盖错误。
- 本次板端单元的 SHA-256 为 `bfeef8c3ac4658e40f531c4628238d9f087143b3b97976057eafb4bb2f46f467`，Agent 可执行文件的 SHA-256 为 `505efb0c50dc42373405fd62fde387fd96d9de0c12b7db2ebf576f63db9ff9d2`。v1.18 覆盖文件的 SHA-256 为 `44fb0e9f53aebeb0d470c9e9fff71ed91bb071a3ff8e191ff32685f3420cefea`。详情见[本轮实验记录](m9_c2_i.md)。

## 维护与回退

- 依赖 `dev-ttyS0.device` 并排在 `network.target` 之后。启动前检查串口占用、已运行的 Agent 和固定二进制摘要，启动后检查主进程的设备文件描述符。锁文件只协调使用同一把锁的进程，不能阻止任意程序另开串口。设备或进程异常时，先查持有者和日志。
- 常态 `-v 3` 为警告及以上。初始化仍可能记录一条 info，Fast DDS 也有独立错误输出。标准输出、错误进入 journal，每 30 秒限流 30 条。日志限流可能丢弃消息，磁盘占用还需用 `journalctl --disk-usage` 单独检查。按 [Ubuntu 22.04 日志配置](https://manpages.ubuntu.com/manpages/jammy/man5/systemd.exec.5.html)检查系统 journal 占用。调试提高日志级别只用于临时前台会话。
- 异常退出按 [systemd 服务策略](https://manpages.ubuntu.com/manpages/jammy/man5/systemd.service.5.html)间隔 2 秒再试，[启动限额](https://manpages.ubuntu.com/manpages/jammy/man5/systemd.unit.5.html)为 60 秒内最多 3 次。触发限额后先排查，修复后再 `sudo systemctl reset-failed eso-xrce-agent.service` 并启动。不要无限重启。
- 变更版本、用户、路径、波特率、域或日志级别时一并复核源码、主单元、drop-in、进程实参和摘要，留存差异。先运行 `systemd-analyze verify /etc/systemd/system/eso-xrce-agent.service`。修改单元后需要 `sudo systemctl daemon-reload`，在授权维护窗内重新启动并复查，禁止在闭环工作期间切换。
- M9-C2-I 之前没有该独立单元。回退到手动启动策略可执行 `sudo systemctl disable --now eso-xrce-agent.service`，核对 inactive、disabled 和串口空闲。独立保留 ESO 服务及 v1.18 覆盖配置。
