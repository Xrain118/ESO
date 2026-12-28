# Tri M1 公式追踪与数值接口

本版对应 [论文 v1](https://arxiv.org/pdf/2512.22957v1) 第 3–7 页及 [Tri M0 现场](../tri_m0_baseline_manifest.md)。PDF SHA-256 为 `790069c4f56680fa0b937d67854beaff2057f74de847f159d3a825d2b63aa4a9`。与 `config/paper_default.yaml` 一致。共用数学沿用 ESO 现存接口。旧表式 (9) 的 FRD 输出映射不适用于 Tri，本文和 [信号契约](uorb_contract.md) 优先。见 [参数字典](parameter_dictionary.md) 和 [验收范围](../tri_m1_acceptance.md)。

## 变量与方向

- NED 顺序为北、东、地，FRD 为前、右、下。`R` 把实际 FRD 映到 NED，`Rd` 把期望 FRD 映到 NED。向量为三维列向量，矩阵在 C++ 按行存储，Hamilton 四元数标量在前，叉乘矩阵 `[a]× b = a × b`。
- `p,v` 及其参考在 NED，单位 m、m/s，`ad` 为 m/s²。偏航从北向东为正，单位 rad。`ω,τ,I` 在实际 FRD，单位 rad/s、N·m、kg·m²。`ωd` 和其导数在期望 FRD，单位 rad/s、rad/s²。`m=mB+mR` 以 kg 计。`n=(0,0,1)`，重力沿 NED 正 Z。
- 论文 `T_vec` 是式 (9) 的 NED 向量，单位 N，物理推力为 `−T_vec`。单推力轴模型有 `T_vec=T R n`。Tri 允许独立侧向推力，不能强制合力平行机体 Z。`force_frd_n=−RᵀT_vec` 仅作诊断。Tri 原生推力和推力残差都用 **NED**，力矩及力矩残差都用 **FRD**。
- 下文 `e` 指跟踪误差，位置为 `p−pd`，姿态为误差四元数向量部 `qv`。ESO 创新单独记 `r=y−h`。时间 t 为本次有效段开始后的样本时间（s）。四元数、旋转矩阵、归一化量及 ε 无量纲，角度按弧度计算。

## 逐式核对

函数来自 `tools/pregme_reference/` 和 `src/pregme_core/`。测试简写 `gain/env/bet/ctrl_pos/ctrl_att/close` 对应 `test/pregme/test_*.py` 已有 `test_m2_<组>_<编号>_*`，其余为现有 gtest 或下文明确的审查条件。编号表示出处，不表示本阶段生成了新参考数据。

|页 / 式|输入、输出与单位|接口|初值、分支和预期|
|---|---|---|---|
|3 / 1|`ṗ=v, v̇=gn−T_vec/m+Δv, Ṙ=R[ω]×, ω̇=I⁻¹(τ−ω×Iω)+Δω`。扰动为 NED m/s² 和 FRD rad/s²|`ModelParameters`、`position_known_acceleration`、`rigid_body_known_angular_acceleration`|初态来自首个有效样本，m>0，I 对称正定。ctrl_pos 03 悬停抵消重力，`FullInertiaAndGyroscopicRoundTrip` 检查耦合|
|3 / 2|`y1=y, y2=Δ, ẏ1=u+y2, ẏ2=Δ̇`，每轴 y 为速度或角速度，u 同对应加速度|`EsoConfig`、`VariableGainEso::update`|扰动未知，不以真值初始化，`EsoGolden` 两组独立时序|
|3 / 3|`r=y−h, Δ̂=αg(r)/ε, ḣ=u+Δ̂`，h、r 同 y，α 为 s⁻¹|`variable_gain_eso_rk4_step`、`variable_gain_eso_estimate`|`h₀=y₀`，创新、估计为零。close 02–03 核对首拍及保持|
|3 / 4|`g(r)=r/(w+d exp(−∣r∣)/(1+exp(−2∣r∣)))`，沿用 SI 数值，输出同 r，w、d 为数值系数|`variable_gain`|gain 01–06 零、奇性、极值、小量斜率、等价与非法参数|
|4 / 包络|`ρ=ρ∞+(ρ₀−ρ∞)exp(−lt)`，逐轴同 e，导数同 e/s|`EnvelopeParameters`、`envelope`、`envelope_dot`|从 ρ₀ 严减趋向正 ρ∞，env 01–05，非法顺序拒绝|
|4 / 5|`b=ė₀+l e₀, β=(e₀+b(1−exp(−ct))/c)exp(−lt)`，b 同 e/s，c、l 为 s⁻¹|`PresetTrajectoryParameters`、`preset_trajectory_b`、`preset_trajectory`、`_dot`、`_ddot`|`β₀=e₀, β̇₀=ė₀`，解析二阶导。bet 01–06 验初末值、小 c、轴独立性和非法输入|
|4 / 6|`uv=gn−T_vec/m`，NED m/s²|`position_known_acceleration`、`tri_position_known_input`|ctrl_pos 03 和 `TriPositiveDownClipsOnlyTheKnownInput`，质量与指令尺度分开|
|4 / 7|`v,uv,hv → Δ̂v`，NED m/s²|`VariableGainEso::update`|`hv₀=v₀`，`PositionMatchesEveryM2Sample` 逐行核对|
|5 / 8|`zp=e−βp, sp=żp+Λp zp`，NED m、m/s。`ṡp=uv+Δv−ad−β̈p+Λp żp`|`position_error_terms`、`position_sliding`|`zp₀=sp₀=0`，ctrl_pos 01、04 验恒等式。双 NaN 无定义，禁止求值|
|5 / 9|`T_vec=m(gn+Δ̂v−ad−β̈p+Λp żp+Kp sp)`，NED N|`position_control_force`、`evaluate_direct_control`|ctrl_pos 02–06 验符号、缩放、闭环与拒绝分支。`TriNedThrustAndBodyTorqueRoundTrip` 验物理量回代|
|5 / 10|`V=spᵀsp/2`，`V̇≤−k‖sp‖²+δv‖sp‖`，m²/s³|`position_error_terms`，证明审查 A|`V₀=0`，ctrl_pos 04 代回得 `ṡp=−Kp sp+Δv−Δ̂v`|
|5 / 11|逐轴 `∣zp,i∣≤Di`，m|`position_error_terms`，审查 A|零初态、正增益，缺扰动界不给保证|
|5 / 12|`∣ep,i∣≤Di+∣βp,i∣`，m|`envelope`，审查 B|ctrl_pos 05、close 05 检查样本严格内含|
|6 / 13|`uω=I⁻¹(τ−ω×Iω)`，实际 FRD rad/s²|`rigid_body_known_angular_acceleration`、`attitude_known_input`|非正定或缺 I 禁用，ctrl_att 07、10|
|6 / 14|`ω,uω,hω → Δ̂ω`，FRD rad/s²|`VariableGainEso::update`|`hω₀=ω₀`，`AttitudeMatchesEveryM2Sample`。Tri 不启动此通道|
|6 / 15|`a=(cosψd,sinψd,0), b3=unit(T_vec), b2=unit(b3×a), b1=b2×b3`，`Rd=[b1 b2 b3]`|`desired_attitude`|ctrl_att 01–02 验右手系。力模 ≤10⁻¹² N 或叉积模 ≤10⁻¹² 拒绝。仅论文构造，Tri 离线接口显式传 Rd|
|6 / 16|`E=RdᵀR → (q0,qv)`，`Q=q0 Id+[qv]×`，`Ω=ω−Eᵀωd`|`attitude_error_terms`|ctrl_att 03–05 验符号、SO(3)、半周退化和非共轴差分|
|6 / 17|`q̇v=QΩ/2, q̇0=−qvᵀΩ/2, Q̇=q̇0 Id+[q̇v]×`，`q̈v=(Q̇Ω+QΩ̇)/2`，s⁻²|`attitude_error_terms`|ctrl_att 05，中心差分与解析导数同向|
|6 / 18|`f=(Q̇Ω−Q(I⁻¹(ω×Iω)+d(Eᵀωd)/dt))/2`，`q̈v=f+Q(I⁻¹τ+Δω)/2`，s⁻²|`attitude_control_torque`|ctrl_att 07 独立展开，保留陀螺项及两项期望导数|
|6 / 19|`zq=qv−βq, sq=żq+Λq zq`，无量纲、s⁻¹|`attitude_error_terms`、`attitude_sliding`|`zq₀=sq₀=0`，ctrl_att 06|
|6 / 20|`ṡq=q̈v−β̈q+Λq żq`，s⁻²|`attitude_error_terms`、`attitude_control_torque`|ctrl_att 06、08 验代入|
|6 / 21|`τ=2 I solve(Q, β̈q−Λq żq−Kq sq−f−QΔ̂ω/2)`，FRD N·m|`attitude_control_torque`、`evaluate_direct_control`|ctrl_att 07、08、10。奇异、异常值无输出|
|7 / 22|`V=sqᵀsq/2`，`V̇≤−k‖sq‖²+δω‖sq‖`，s⁻³|`attitude_error_terms`，审查 A|`V₀=0`，ctrl_att 08 得 `ṡq=−Kq sq+Q(Δω−Δ̂ω)/2`|
|7 / 23|`∣zq,i∣≤Di`，无量纲|`attitude_error_terms`，审查 A|用 `‖Q‖/2≤1`，未知界不准入|
|7 / 24|`∣qv,i∣≤Di+∣βq,i∣`，无量纲|`envelope`，审查 B|ctrl_att 09、close 05 验样本内含，触边失败|

## 证明适用条件与勘误

**审查 A。** 取 `k=λmin(K)>0`，δ 为相应 ESO 估计误差的范数上界。零初态、全段同一有效界时，`‖s‖≤δ/k`，`Di=δ/(Λii k)`。δ 取零且 s 初值为零应保持零。若 K 或 Λ 非正、初值不匹配、扰动或导数界不成立，不可套用定理。切换到收敛后较小的 δf 时须保留旧状态的衰减项，不能将历史误差瞬间清零。

**审查 B。** 两定理陈述中分母的 `ϵp,0,i` 和 `ϵq,0,i` 依第 5、7 页证明展开。取 `A=ρ₀,i−∣e₀,i∣`，须有 `Df,i < min(ρ∞,i,A)` 且 `ci > ∣bi∣/(A−Df,i)`，等号拒绝。例如 A=1、ρ∞=0.5、Df=0.25、∣b∣=0.75 时 c=2 通过这两项，c=1 拒绝。还须全程验证含过渡项的界与 `∣βi∣` 之和严格小于 `ρi`。不能默认 `∣β∣` 单调，初误差零而初导数非零即可反例。Tri 缺实测界和收敛时刻，仅接受公式及夹具检查，不宣称连续时间保障。

- 图 2 与式 (9) 冲突处取编号式的 `mR、p̈d、+Kp sp`，由式 (8) 代回确定负反馈。姿态证明的 `ṡp` 按式 (22) 读作 `ṡq`。第 IV 节 `εq` 对应 `εω`，Kq 和 Λq 由式 (19)–(22) 定为 s⁻¹。
- 保留 ESO 已验证的姿态 v2 约定。由 `Ė=−[ωd]×E+E[ω]×` 得 `ωd=vee(RdᵀṘd)`，映回实际 FRD 必须用 `Eᵀωd`。其导数为 `−ω×(Eᵀωd)+Eᵀω̇d`。式 (16) 后原印的左乘方向不直接沿用。以上为工程裁决，未获作者勘误确认。

## 离散与失效

两套 ESO 各持一份 `VariableGainEso`。首个有效样本仅初始化。后续使用本通道相邻采样微秒差乘 10⁻⁶，以前拍 y、u 零阶保持作经典 RK4，当前 y 计算创新。`update_interval` 仅接收终点严格递增且完整覆盖的分段，失败不得部分提交。重复不消费新值，零戳、倒退、越界、非有限、无效配置均不得积分。`EsoBoundaries` 验证锁存和显式 reset。上游丢包及重锁见 [信号契约](uorb_contract.md)。

包络与预设轨迹逐轴解析计算，t<0 或非法参数拒绝。用 `−expm1(−ct)`，0<c<10⁻⁶ s⁻¹ 取可去奇点极限 `(e₀+bt)exp(−lt)`。初导数来自 v−vd 或 QΩ/2。初态不在开包络内时禁止宣称满足性能。`DirectControlSample` 显式传入 `PresetSample` 三元组和期望姿态及其两阶运动量。无期望角速率和角加速度时不得以零替代。期望姿态差分策略为同半球四元数对数差分、二次差分及低通，未取得足够连续历史前无效。Tri 本轮未接入该生成器。

旋转正交和行列式容差 10⁻¹⁰，误差四元数选正标量，q0≤10⁻⁸ 拒绝。离线控制保留未裁剪值，逐轴绝对值大于 1 和 Tri 正下向需求单独标记。未验证联合分配域、幅值与变化率前，飞行输出始终关闭。不得用未知限幅、测量惯量或论文未给的周期填平缺口。
