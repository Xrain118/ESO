# M9-D1 单机四旋翼实机参数离线标定报告

2026-12-27 · WSL Ubuntu 主机 · **离线工具链回归通过，实机参数状态 INCOMPLETE。**

空白表可以验证导入、缺项处理和安全回退。当前无法确定实机质量、质心、惯量、动力曲线与四个物理分母。没有生成 measured_frd 配置，没有开启 Mode 1 或任何控制输出。软件通过不代表实机验收。

[命令与全流程示例](../tools/calibration/README.md) · [数据格式和单位](../tools/calibration/formats.md) · [本机交付结果](../output/m9-d1/delivery/) · [自动化结果](../output/m9-d1/delivery/regression/tests.txt)

## 1. 边界和可追溯性

开发仅新增本工作区 `tools/calibration/`、本报告和独立 `output/m9-d1/`。主工作树原有更改保持原状。D0 位于 `/home/ubuntu/ESO-m9-d0`，提交 `c67955ef4fae35e909608113d8edeaacb18e23c7`。已核对该树的 docs/m9_d0_shadow_report.md、参数字典 P1 v1、硬件模板、加载器、摘要代码、观测器和消息定义。D0 明确未取得实机标定与实机 Mode 1 验收。D1 的分析中间量及审核状态均不扩充 ROS 参数表。

直接引用 D0 的 hardware_digest。主机探针编译其真实 C++ 读取器和 known_input，并通过原 d0_isolate.sh 在隔离网络、IPC、挂载与私有共享内存中加载，仅有回环接口。见[隔离记录](../output/m9-d1/delivery/blank/isolated/isolation.log)。不运行飞控或业务节点，不回放到真实 DDS。未接触 COM5、COM9、飞控、鲁班猫，不修改 PX4、固件、C2-J、板端环境、历史归档或原始工作簿。未部署或生成飞控写入脚本。

## 2. 空白 Excel

原件为桌面 `新建 XLS 工作表.xls`，BIFF8，读取“实机标定”。输入前后 SHA-256 均为 `366341e97c3a52d0cd3f9f14a63c1a18ec7f5079cdf71d083e3be9cec516cd75`。

| A | B | P | C | 编号总数 | 有效值 | 缺失分量，含选填 | 错误 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 44 | 38 | 12 | 18 | 112 | 0 | 346 | 0 |

表头所述 1.7 kg 和 450 mm 仅是名义描述。没有把建议精度当作误差。346 包括每个多值行的子项、替代方案和可选项，不代表必须做 346 次测量。

[原始记录](../output/m9-d1/delivery/blank/raw.json) · [SI 数据](../output/m9-d1/delivery/blank/si.json) · [逐项缺失 CSV](../output/m9-d1/delivery/blank/missing.csv) · [完整性报告](../output/m9-d1/delivery/blank/completeness.md) · [P1 来源清单骨架](../output/m9-d1/delivery/blank/required.json)

## 3. 封板快照只读审计

读取 `/home/ubuntu/px4-hil-artifacts/m9-c2-k-m0-seal-20261227-1206/raw/params-final.json`，SHA-256 为 `87e78a8e64e75b5bcada8a7f5f01ff54f0bae1905701fae6c48eee94b6fb792d`。总计 1830 项，筛出 CA、PWM、DShot、BAT、MPC 等相关参数 656 项。所有候选值均留空。

使用 `/home/ubuntu/PX4-Autopilot-v1.18.0-hil` 提交 `935addf1d6bec6e955b155494a52e7eb4b750eb3` 的本地源码。按照 ActuatorEffectivenessRotors.cpp 计算效率矩阵，按 ControlAllocator.cpp 逐行清除弱控制权。实际编译 ControlAllocation.cpp 和 ControlAllocationPseudoInverse.cpp，以六个单位输入取得归一化混控矩阵。CA_METHOD=2 在多旋翼选择顺序去饱和。当前复现未饱和线性段，不推断越界后的实际输出。

| 检查 | 结果 |
|---|---|
| Rotor 0–3 | 位置依次为 (1,1,0)、(−1,−1,0)、(1,−1,0)、(−1,1,0)，轴均为 (0,0,−1)。不可直接作为实测几何 |
| CT 与 KM | CT 均为 6.5，KM 为 +0.05、+0.05、−0.05、−0.05。推断俯视 CCW、CCW、CW、CW，待接线和实物核实 |
| 弱控制权和有效秩 | 只有 Fx、Fy 行清零。偏航元素绝对值 0.325，大于 0.05。四轴秩 4，响应对角均正，向上对应负 z |
| 数值交叉验证 | PX4 与独立 SVD 混控矩阵最大差 6×10⁻⁸。四轴响应最大交叉项约 6.11×10⁻¹⁶ |
| 单路余量 | 用快照 MPC_THR_HOVER=0.5 做线性探针，四路输出和到最近端点的余量均约 0.5。实际悬停余量未知 |
| 映射与动力 | 没有四路唯一电机功能映射，MAIN/AUX 功能均为 0。THR_MDL_FAC=0、DSHOT_MIN=0.055、BAT1_N_CELLS=0，不能证明实机协议、端点、电池或力效一致 |

[只读审计](../output/m9-d1/delivery/blank/audit.md) · [矩阵、源码摘要与告警](../output/m9-d1/delivery/blank/audit.json) · [差异和留空依据](../output/m9-d1/delivery/blank/diff.csv)

## 4. 物理模型及 P1 回读

- [人工合成四旋翼](../tools/calibration/fixtures/quad.json) 采用 1.6 kg、0.48 m 对角轴距、四个均匀长方体、两个电压和独立反扭矩数据。主惯量约为 0.0464133、0.0465333、0.0927067 kg·m²。测试另用三维 Gauss 节点积分验证有偏心和非对角项的惯量，验证 CAD 旋转、惯性积符号和移轴。
- 两组拟合系数均为 0.4。16 V、h=0.5、快照模型系数为 0 时，合成 D_T 为 31.38128 N/单位，D_R、D_P、D_Y 约为 4.46719、4.46719、0.670079 N·m/单位。与解析解及物理力矩中心差分一致。14 V 沿用该指令时推力短缺 3.490 N，已标记工作点不成立。无反扭矩证据的负例保留空值。上述数值只属于合成夹具。
- [未标定 YAML](../output/m9-d1/delivery/blank/unverified.yaml) 与 D0 模板一致，Mode 0，输出和仿真时钟均关闭。[真实加载结果](../output/m9-d1/delivery/blank/validation.json) 为 unverified、calibrated=false，硬件摘要 unset，水印 unverified:unset:unset。D0 不允许向未标定模板填入局部参数。
- 独立 [D0 合成身份验证](../output/m9-d1/delivery/regression/cases/test_cpp_readback_and_tamper0/validation.json) 仅在测试目录执行。摘要 `47dc5cc52777d20ef7cba6ff1ccc5f23427c8a1e3d63a47ba3b7a2dc21f97e0c`，水印 `synthetic_test_only:test-1:47dc5cc52777`。非水平姿态和含非对角惯量的两路 known_input 与 C++ 最大绝对差 8.88×10⁻¹⁶。修改质量不更新摘要、将合成身份送交硬件策略均被拒绝。实测正向加载仍待 P1 证据包。

[合成分析](../output/m9-d1/delivery/quad/analysis.json) · [来源与区间](../output/m9-d1/delivery/quad/estimates.json) · [16 V 曲线](../output/m9-d1/delivery/quad/curve0.svg) · [14 V 曲线](../output/m9-d1/delivery/quad/curve1.svg)

## 5. 历史回放与限制

| 输入 | 本次复算 |
|---|---|
| [T10 x500 ROS 2 bag](../output/m9-d1/delivery/t10/log.md) | 两通道共 31,047 次有效配对，919 次缺少因果输入或超龄，1 次复位。全段前四路有 141 帧饱和。悬停窗口未见四路饱和 |
| [T10 悬停](../output/m9-d1/delivery/t10/log.json) | phases.csv 的 42.964–54.964 s，1,199 个合格样本。h 中位数 0.7281612，反算 27.80135 N/单位，历史配置为 27.8 |
| [G5 x500 ULog](../output/m9-d1/delivery/ulog/log.md) | 9,571 次有效配对，11 帧四路饱和。电压与指令相关系数 −0.467，电压与垂向扰动 −0.688。未指定悬停窗口，无 ESO 状态可逐条对照 |
| [G5 外力 CSV](../output/m9-d1/delivery/csv/external.csv) | 11,219 条仿真外力矩转为 FRD。未把外部扰动当成原生力矩指令。另测试了项目两种 SI ESO CSV |

T10 的 15,529 条可对照通道状态中，70 条输入配对戳不一致，最大差 8 ms。见[逐条差异](../output/m9-d1/delivery/t10/status_delta.csv)。历史订阅者与录包接收顺序可能不同，未确认全部差异成因。离线回放没有重建完整的节点双时钟、回调顺序和全部安全门。不能把配对戳相同等同于整个积分历史相同。没有宣称逐帧一致。

历史 x500 采用两份日志共同可用的仿真基准配置。电机时间常数按上升 12.5 ms、下降 25 ms 做近似。等效动力残差包含地面支撑、外扰、速度差分噪声及模型误差。未扣除未知滤波延迟。测量谱并非纯噪声谱，相关峰不单独证明电机时延。[角速度谱](../output/m9-d1/delivery/t10/vehicle_angular_velocity.svg)与[平动扰动](../output/m9-d1/delivery/t10/position_disturbance.svg)仅用于离线诊断。静态悬停不能辨识全部惯量或力矩分母。

## 6. 自动化验证与已知问题

本次统一入口 test 完成 36 项，全部通过，无跳过。覆盖 BIFF8 空表、乱序重复和错误单元格、实测零值、单位、缺附件、非法质量、非正定与非对称惯量、偏心、编号与旋向、驱动反解、动力拟合、无偏航、弱控制权、秩和饱和、D0 回读与篡改、保持输入、对时与缺流，以及历史文件集成测试。另验证重复输出路径被拒绝，六份结果清单共 162 项文件哈希一致，22 个 SVG 可解析。

开发过程中首次依赖下载超时，改在本次输出树补齐。PX4 主机编译补齐头文件路径和导出宏。D0 探针首次参数计数错误，修正后回读成功。最初把全部 16 个槽位计入饱和，历史包内后 12 个闲置槽位也标记为上限。现仅统计前四路，并以闲置槽位全标记的用例防止回归。未修改预期值来跳过失败。开发试跑目录未覆盖，正式结果取 `output/m9-d1/delivery/`。

## 7. 仍需提供的材料

1. **先补 A01–06、A17–19、A21。** 同一装机构型的实测起飞质量、两条轴距、质心三分量和参照面，四个电机的 FRD 位置、轴向、编号、旋向、端口及俯视证据。确认桨盘平面和电机安装平面的高差。
2. **动力与供电。** A10–16、A20、B00、P 行或原厂力效原表。明确电机、桨、电池、电调协议、有效端点、怠速和油门定义。提供相同工况的负载电压、电流、机械转速、推力及反扭矩，或可核实的机械轴功率、力矩推力比。缺反扭矩时偏航分母继续留空。
3. **惯量二选一。** B01–04 的完整质心张量、CAD 轴和惯性积约定，或 C 类部件质量、自身质心、外形尺寸、方向、误差和漏件说明。部件估算不能自动升级为实测。
4. **已有获准日志与传感器记录。** A07–09、B09–16 的时间窗、对时、原生设定值、速度、姿态、角速度、分配状态、电压电流、滤波和电机动态，以及同一架次参数快照。需要动态激励记录才能评估力矩响应。本清单不要求操作设备或新增飞行。
5. **P1 复核。** 机体版本、各项来源和误差、真实分母适用工况、位置与姿态 ESO 增益、时间预算及软件复核记录。B17–21 有已确定的限制再补。材料齐全后按使用说明离线生成候选并核对摘要，实机验收另行进行。

