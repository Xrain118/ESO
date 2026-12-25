# Dragonfly 的 PX4 角速度 DDS 补丁

[增量补丁](px4-v1.16.2-dragonfly-angular-velocity.patch)只用于从 Dragonfly 远端 `main` 的 `8a272e61b05e95f82e57468e46fb77cfe6c01432` 复原 PX4 v1.16.2 矢量控制链。该提交的 `src/dragonfly_flight/config/px4_vector/px4_v1.16.2_vector.patch` 增加了分配状态和三路设定值，但沿用上游注释掉的角速度。已检查该提交的其他文件，未找到另行启用角速度的逻辑。

此增量只在 `src/modules/uxrce_dds_client/dds_topics.yaml` 的 `publications` 中启用 `/fmu/out/vehicle_angular_velocity`，类型为 `px4_msgs::msg::VehicleAngularVelocity`。未修改消息定义、输入订阅、控制器、分配器或输出权限。角速度使用 `timestamp_sample`，详见 [ESO 八路输入契约](../docs/uorb_contract.md)。

## 选择适用的补丁

| 现有基线 | 处理 |
|---|---|
| PX4 v1.16.2 上游 `54f0455ffcd755534539a7cf33a09a20bf71d29d` + 上述远端矢量补丁 | 先核对下表中的补丁前 YAML 哈希，再应用本增量。单独在干净 PX4 上取消注释仍缺少其他四路导出。 |
| [本机 M0](../docs/baseline_manifest.md) 的 `platform/px4/common/px4_v1.16.2_dragonfly_common.patch` | 已有角速度。跳过本增量，旧矢量补丁也不要和拆分后的共用补丁叠加。 |
| PX4 v1.18.0 HIL `935addf1d6bec6e955b155494a52e7eb4b750eb3` | 使用该版本独立的 `px4-v1.18.0-c1-dds.patch`。本目录的 v1.16.2 增量不适用。 |

| 文件或状态 | SHA-256 |
|---|---|
| 远端矢量补丁 | `b229800a3c44aea98e6e8bbec7b67084d3643057a92928aa8012e6d26bf016f3` |
| 仅应用该矢量补丁后的 YAML | `1442309a39354670b1060882eddcd223b3ea62904a2af91e021d1b2cff21c80e` |
| 本目录的角速度增量 | `2baf63b0cd76846d851d86b914ccd9c5d3e1db2a2328491fbcfd607fb864af49` |
| 应用增量后的 YAML，与 M0 一致 | `8aad2fb8b3fd741074250f5a638cf982821ccc1a7a7abe213f12d1050a0b6c7b` |

## 在 WSL 隔离复核

从本地 Git 对象提取远端固定提交和 PX4 涉及的源码目录。下面的命令只在 `/tmp` 新建目录内应用补丁，保留结果供检查。`git apply --check` 仅判断上下文能否匹配，另用哈希核对补丁前后的完整 YAML。

```bash
set -euo pipefail
cd /home/ubuntu/ESO
delta="$PWD/patches/px4-v1.16.2-dragonfly-angular-velocity.patch"
tmp_dir="$(mktemp -d /tmp/eso-dds.XXXXXXXX)"
px4=/home/ubuntu/PX4-Autopilot
dds=src/modules/uxrce_dds_client/dds_topics.yaml
git -C /home/ubuntu/Dragonfly show \
  8a272e61b05e95f82e57468e46fb77cfe6c01432:src/dragonfly_flight/config/px4_vector/px4_v1.16.2_vector.patch \
  > "$tmp_dir/vector.patch"
git -C "$px4" archive 54f0455ffcd755534539a7cf33a09a20bf71d29d \
  ROMFS/px4fmu_common/init.d-posix/airframes src/lib/control_allocation \
  src/modules/control_allocator src/modules/mc_pos_control src/modules/uxrce_dds_client \
  | tar -xf - -C "$tmp_dir"
cd "$tmp_dir"
git apply --check vector.patch
git apply vector.patch
echo "1442309a39354670b1060882eddcd223b3ea62904a2af91e021d1b2cff21c80e  $dds" | sha256sum -c -
git apply --check "$delta"
git apply "$delta"
echo "8aad2fb8b3fd741074250f5a638cf982821ccc1a7a7abe213f12d1050a0b6c7b  $dds" | sha256sum -c -
git apply --reverse --check "$delta"
```

已在临时目录验证正向叠加、拒绝重复应用、反向恢复、单独套用 M0 共用补丁。两条 v1.16.2 路径的最终 YAML 与本地 M0 文件逐字节一致。对 v1.18.0 上游 YAML 应用本增量的检查按预期失败，应用独立 C1 补丁后与本机 HIL 树中的 YAML 逐字节一致。解析两套最终 YAML 后，八路所需的 `publications` 各出现一次。

## v1.18.0 HIL 的消息差异

两版 `msg/versioned/VehicleAngularVelocity.msg` 的 `MESSAGE_VERSION` 均为 0，ROS 侧角速度均无版本后缀。其他两路的后缀来自消息版本，不能仅比较 YAML 的主题字符串。

| ROS 侧主题（省略 `/fmu/out/`） | v1.16.2 矢量补丁 + 本增量 | v1.18.0 + C1 |
|---|---|---|
| 角速度 | `vehicle_angular_velocity` | `vehicle_angular_velocity` |
| 本地位置 | `vehicle_local_position` | `vehicle_local_position_v1` |
| 飞行状态 | `vehicle_status_v1` | `vehicle_status_v4` |

本机四旋翼工作区中的 `patches/px4-v1.18.0-c1-dds.patch`（SHA-256 `46abcd271c8db9fb5ec87d04fd1c54ac1be5d8f1e38a4b4a737c7635e487c023`）将角速度、推力和力矩设定值的发布上限设为 100 Hz，分配状态和本地位置设定值为 50 Hz。v1.16.2 本增量未指定 `rate_limit`。上限不能替代实测频率。C1 只覆盖消息导出，未移植 Dragonfly 分配器。以上验证仅覆盖源码与配置，未编译、刷写或联调飞控。
