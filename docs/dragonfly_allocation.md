# Dragonfly 三组双轴倾转的控制分配推导与离线校验

[离线脚本](../tools/verify_dragonfly_allocation.py)核对研制报告的三组点力解、桌面原机片段的角度和推力截断，以及截断后还剩多少合力与力矩误差。**解析解能精确回代，只能证明理想静力模型自洽。** 实际六旋翼受各组共轴向、角度、转速和动态响应约束。ESO 不分配电机或倾转舵机，生产分配权保留在 PX4。

## 1. 两条输入链

[报告样机与证据](hardware_platform.md)对应用户提供的实物设计。桌面目录“为测试倾转涵道HTE保存三元矢量原版代码”中的 `PositionControl.cpp` 和 `ControlAllocationSequentialDesaturation.cpp` 用于核对原始算法，文件 SHA-256 分别为 `e77454b097b3ead58a9cc370371c9741f7f0d1f84549f36b36bf29760a04c222` 和 `cdea39dc8101d1121e66386be6da6dd5d93aaa082b5f51c8497e4fa0d9d9dad9`。

桌面 5 份源码均与[远端首次接入清单](https://github.com/Xrain118/Dragonfly/blob/8a272e61b05e95f82e57468e46fb77cfe6c01432/src/dragonfly_flight/config/px4_vector/manifest.json)的 `source_sha256` 一致。该目录缺少完整 PX4 工程、对应分配器头文件及实飞构建记录。哈希只能认定存档内容一致，无法确认作者最新版本或实飞所用固件。

仿真实现按 [Dragonfly 8a272e6 中的矢量控制补丁](https://github.com/Xrain118/Dragonfly/blob/8a272e61b05e95f82e57468e46fb77cfe6c01432/src/dragonfly_flight/config/px4_vector/px4_v1.16.2_vector.patch)核对。文中 WSL 分配器行号对应该版本的 PX4 v1.16.2 实现。机载 [ESO f744eb5](https://github.com/Xrain118/ESO/tree/f744eb535e03939c9b10f5535e569be70004ec6f) 的 v1.18.0 C1 规定只读，不能由此推断 v1.18.0 已含同一分配器。

本文使用世界系 NED（北、东、下）、机体系 FRD（前、右、下），$R$ 把 FRD 向量旋转到 NED。位移用 m，力用 N，力矩用 N·m。脚本的六维量顺序统一为 $[F_x,F_y,F_z,\tau_x,\tau_y,\tau_z]$，力矩默认绕质心。PX4 内部 `_control_sp` 的前三项是力矩，后三项才是推力。

| 核对项 | 桌面原机片段 | WSL 中带 Dragonfly 补丁的 PX4 v1.16.2 |
|---|---|---|
| 位置环输出 | `thrust_body` 携带 NED 归一化量，分配器再旋转到 FRD | 位置环用当前姿态转到 FRD，`thrust_body` 已在机体系 |
| 推力换算 | 片段固定 $A_{\max}=24.5$ m/s² 和 $m_0=8$ kg，乘积 196 N | `DF_MASS × DF_ACC`，来自本次加载的模型参数 |
| 力矩换算 | FRD 分轴乘 $(38,38,25)$ N·m | 在 FLU 用完整惯量矩阵和 `DF_RATE` 换算，再计入质心偏置 |
| 分配方式 | 三组理想分力，每组两桨均分，单独裁剪角度与推力 | 同组两桨共享方向，各桨推力独立，非线性有界求解 |
| 可核查的反馈 | 所给 `allocate()` 片段未展示裁剪后的六维回代 | 从限幅后的执行器**设定值**重建分配量并计算残差 |

两条链在非水平姿态、非零偏航或有横向推力时尤其容易混淆。把桌面片段的 NED 数值送往 WSL 的 FRD 接口会漏做旋转，对已有 FRD 再乘 $R^T$ 会重复旋转。默认悬停案例只检验静态量纲，单靠水平零偏航悬停分辨不了两种接口。

### 1.1 目标物理量与片段保护

研制报告正文第 6–7 页式（1）对应的无扰动推力需求为

$$
F_B=mR^T(a_{\rm NED}-g e_3),\qquad e_3=(0,0,1)^T .
$$

这里 $a_{\rm NED}$ 为期望运动加速度，$F_B$ 为旋翼合力，不含重力。取报告正文第 3–4 页的质量合计 $5.80+2.15=7.95$ kg，按 $g=9.81$ m/s²，水平静止需要 $F_B=(0,0,-77.9895)$ N。此处用报告值生成算例。桌面片段仍按 8 kg 换算，若输入相同归一化悬停量 $-9.81/24.5$，会得到 $-78.48$ N。两项相差 $0.4905$ N。两种质量都不自动写入机载配置。

桌面 `PositionControl.cpp` 第 242–252、311–315 行先减重力、除以 24.5，再把位置环处理后的 NED 量写入 `thrust_body`。第 213 行的水平抗积分饱和仍用 $g/\text{hover_thrust}$，需单独核对其与 24.5 的一致性。`ControlAllocationSequentialDesaturation.cpp` 第 27–69 行把归一化推力乘回 24.5，裁去 NED 正向向下分量，再用 $R^T$ 转入 FRD 并乘 8。代码中的力矩尺度和质量都留有待修订标记。

脚本从 FRD 物理力 $F_B$ 开始，跳过上游控制器。设 $n_B=R^Te_3$，则片段的保护和低推力判据可等价写成

$$
F=F_B-\max(0,n_B^TF_B)n_B,\qquad
a_z^{\rm ref}=\min(0,n_B^TF_B/m_0),\qquad
\text{低推力条件为 }-a_z^{\rm ref}<2\ {\rm m/s^2}.
$$

这里的 $a_z^{\rm ref}$ 是**推力对应的 NED 加速度分量**，不可拿 FRD 的 $F_z$、总推力范数或减重力前的加速度替代。比较为严格小于，等于 2 时进入正常反解。默认算例按 8 kg 反推得到 $-9.7486875$ m/s²。脚本拒绝无效姿态，未沿用原片段的单位姿态回退。

## 2. 三组点力的解析解

### 2.1 几何、参考点和秩

按报告式（2）及桌面片段第 72–80 行，在 FRD 中记 $O$ 为三组中心构成的等边三角形的几何中心，$d>0$ 为从 $O$ 到各动力组中心的距离。三个点力的作用位置为

$$
r_1=d(\sqrt3/2,1/2,0)^T,\quad
r_2=d(0,-1,0)^T,\quad
r_3=d(-\sqrt3/2,1/2,0)^T .
$$

脚本默认 $d=0.81$ m，取自桌面片段第 54 行。报告给出的 0.375 m 是**同组两旋翼之间的距离**，不能用作这里的 $d$。质心 $C$ 相对 $O$ 的位移记作 $c=\overrightarrow{OC}$。桌面片段未显式处理偏心，脚本默认 $c=0$，可另给偏心量做敏感性检查。

每组理想分力为 $f_i$。记 $[r]_\times v=r\times v$，$f=[f_1^T,f_2^T,f_3^T]^T$。忽略组内差动和反扭矩时，

$$
A_C f =
\begin{bmatrix}
I_3&I_3&I_3\\
[r_1-c]_\times &[r_2-c]_\times &[r_3-c]_\times
\end{bmatrix} f =
\begin{bmatrix}F\\\tau_C\end{bmatrix}.
$$

$A_C$ 是 $6\times9$ 矩阵。绕几何中心的目标力矩为 $T=\tau_O=\tau_C+c\times F$。反向回代时用 $\tau_C=\tau_O-c\times F$。改变参考点相当于可逆的行变换，秩和零空间不变。

在 $O$ 处，$\sum_i r_i=0$，且 $[r]_\times[r]_\times^T=\|r\|^2I_3-rr^T$。于是

$$
A_O A_O^T=\operatorname{diag}(3I_3,J),\qquad
J=\sum_i(\|r_i\|^2I_3-r_i r_i^T)
=d^2\operatorname{diag}(3/2,3/2,3).
$$

$J$ 是几何矩阵，量纲 m²，与机体质量惯量不同。$d>0$ 时 $A_O$ 满行秩 6，零空间维数为 3。若三组中心重合或共线，沿某些轴的力矩无法产生，须重新检查矩阵秩。即使点力模型满秩，受约束的机构也可能在当前倾角或推力下失去某个方向的控制能力。

### 2.2 最小范数与零空间

在满足目标合力和力矩的分力中，最小化 $\sum_i\|f_i\|^2$ 的唯一解为

$$
f^\star=A_O^T(A_OA_O^T)^{-1}
\begin{bmatrix}F\\T\end{bmatrix},\qquad
f_i^\star=F/3+b\times r_i,\qquad
b=J^{-1}T=\frac{1}{3d^2}(2T_x,2T_y,T_z)^T .
$$

这给出报告式（3）中 $b$ 的来源。分力相加时叉乘项相消，力矩相加时 $\sum_i r_i\times(b\times r_i)=Jb=T$。平移到质心并保留相同合力后，可行解集合不变，所以也可用 $A_C^+[F^T,\tau_C^T]^T$ 独立核对。

全部解都能写成 $f^\star+(I_9-A_C^+A_C)v$。例如沿三角形一条边对两端施加等大反向的共线内力，不改变外部合力或合力矩。最小范数解与这些零空间分量正交，只优化组力平方和。它没有优化功耗、角度变化或饱和余量。直接截断某一组后也没有自动调用零空间重新分配。

### 2.3 与桌面九个分量逐项核对

下表给出 $f_i-F/3$。将每项加上相应的 $F_x/3,F_y/3,F_z/3$ 即得 `F_x_i`、`F_y_i`、`F_z_i`。力矩使用上节平移后的 $T$。

| 动力组 | $x$ 分力增量 | $y$ 分力增量 | $z$ 分力增量 |
|---|---:|---:|---:|
| 1 | $-T_z/(6d)$ | $\sqrt3 T_z/(6d)$ | $(T_x-\sqrt3 T_y)/(3d)$ |
| 2 | $T_z/(3d)$ | $0$ | $-2T_x/(3d)$ |
| 3 | $-T_z/(6d)$ | $-\sqrt3 T_z/(6d)$ | $(T_x+\sqrt3 T_y)/(3d)$ |

纯横滚时，三组 $z$ 分力增量按 $(1,-2,1)T_x/(3d)$ 分布，与报告表 4 的关系一致。取 $d=0.81$ m、$c=0$、$T_x=2.43$ N·m 作为独立算例，增量为 $(1,-2,1)$ N。FRD 的上推力沿负 $z$，因此第二组向上的推力增大，第一、三组减小。纯俯仰只改变第一、三组的 $z$ 分力，纯偏航只需三组平面内的切向增量。

## 3. 从理想组力到截断后的静态回代

### 3.1 两轴反解和安装方向

对每组 $f_i=(x,y,z)^T$，令 $h=\sqrt{y^2+z^2}$、$s=\|f_i\|$。报告式（4）与桌面片段第 87–115 行对应的反解和正向单位向量为

$$
\alpha=\operatorname{atan2}(z,y),\qquad
\beta=\operatorname{atan2}(-x,h),\qquad
u(\alpha,\beta)=
\begin{bmatrix}-\sin\beta\\\cos\beta\cos\alpha\\\cos\beta\sin\alpha\end{bmatrix}.
$$

当 $h>0$ 且不截断时，$s\,u=f_i$。水平悬停的物理角为 $\alpha=-\pi/2,\ \beta=0$。片段第 97 行对第三组安装角反号。记 $\sigma=(1,1,-1)$，则限幅后的物理角和组力为

$$
\bar\alpha_i=\sigma_i\operatorname{clip}(\sigma_i\alpha_i,-179^\circ,179^\circ),\qquad
\bar\beta_i=\operatorname{clip}(\beta_i,-45^\circ,45^\circ),\qquad
\hat f_i=2\min(s_i/2,37\,{\rm N})\,u(\bar\alpha_i,\bar\beta_i).
$$

报告中的 $\alpha$ 总行程 358° 对应两端各 179°。片段的 $\beta$ 编码范围为 ±135°，实际截断在 ±45°。同组两桨等分，片段第 118–127 行对单桨设 37 N 上限，因此每组至多 74 N。该数值仅复核旧逻辑。工具复用了原常量 `PI=3.1416`，所以锁定低推力角时会出现很小的横向分量。

| 情况 | 校验工具如何处理 |
|---|---|
| $s=0$ | 方向无物理意义，回代组力为零。静态结果无法决定下一拍的舵机姿态。 |
| $s>0,\ h\approx0$ | 纯 $x$ 方向使 $\alpha$ 不唯一。若需要正常反解，$\beta$ 截断后方向取决于未知的 $\alpha$，输出 `singular` 标记和 `null` 回代结果。 |
| 低推力 | 优先锁定物理角 $(-\pi/2,0)$，保留经限幅的组力大小。此时即使有横向目标也可能无法产生相应横向力。 |
| 截断或跨越角度分支 | 按静态角度回代，可能同时改变合力和力矩。靠近 ±π 时还须检查实际机械路径和速率。 |

### 3.2 六维残差

把截断后的三组向量按原顺序堆叠为 $\hat f$。实际用于静态回代的质心力矩为 $\sum_i(r_i-c)\times\hat f_i$。如果先在几何中心回代，须用**回代得到的合力**扣减质心偏置项，不能继续使用目标合力。

$$
\hat w_C=A_C\hat f,\qquad
e=\begin{bmatrix}F_B\\\tau_C\end{bmatrix}-\hat w_C
=\begin{bmatrix}F_B-F\\0\end{bmatrix}+A_C(f^\star-\hat f).
$$

第一项反映正 NED $z$ 保护造成的误差，第二项反映锁定、角度或推力截断。力和力矩的量纲不同，应分轴或分组检查，不宜将六项直接求一个无权重的总范数。这里的 $\hat w_C$ 是模型预计值，没有测量倾转跟随误差或旋翼推力。

### 3.3 大横滚的支撑方向

报告正文第 11–14 页表 6、7、9 给出一次室外飞行。解锁后第 14–60 s，按时间连续展开的**机身横滚估计值**从最低 −239.72° 到最高 +61.74°，峰峰值 301.46°。同期 α、β **指令**约为 −155° 至 +152°、−7.5° 至 +11.1°。这三项分别描述机身姿态和两类舵机指令，不能互相替代。

桌面 `PositionControl.cpp` 第 104–133、300–315 行将两路 AUX 目标分别低通滤波后相加，并用横滚、零俯仰和期望偏航生成四元数。注释写的是 60° 与 240°，实际系数为 70°、280°，另有 14.4° 偏置。若两路独立取满量程并等待滤波稳定，

$$
\rho_d = 35^\circ u_1 + 140^\circ u_2 - 90.6^\circ,\quad
u_1,u_2\in[-1,1],\quad
\rho_d\in[-265.6^\circ,84.4^\circ].
$$

350° 是代码的理论指令跨度。遥控器混控、实际端点及当次固件均待核对。对纯横滚 $\rho$、竖直支撑、零附加力矩和居中质心，代入第 1.1 与 3.1 节，

$$
F_B = -mg(0,\sin\rho,\cos\rho)^T,\qquad
\alpha_1=\alpha_2=\operatorname{wrap}_{[-180^\circ,180^\circ]}(-90^\circ-\rho),\quad
\alpha_3=-\alpha_1,\quad \beta_i=0.
$$

这里的 $\alpha_i$ 按舵机安装方向表示。$\rho=-180^\circ$ 时目标沿 FRD 正 $z$，三组 α 依次为 +90°、+90°、−90°。此工况下角度分支在 +90° 或等价的 −270°，均在实飞区间之外。对 +89.9° 与 +90.1° 的测试能复现第一组约 358° 的指令差，不能据此推断该次飞行出现跳变。

按桌面常量 8 kg、测试重力 9.81 m/s²，以 0.01° 步长含端点检查。原 `allocate()` 函数的隔离测试与仓库内[静态回归](../test/test_dragonfly_allocation.py)均未发现此工况下的截断或分支跳变。隔离测试使用合成姿态代替飞控订阅。以下点数是计算网格大小，实飞日志没有逐点参与计算。

| 机身横滚区间 | 点数 | 第 1、2 组 α 范围 |
|---|---:|---:|
| 报告估计值 −239.72° 至 +61.74° | 30,147 | −151.74° 至 +149.72° |
| AUX 理论目标 −265.6° 至 +84.4° | 35,001 | −174.4° 至 +175.6° |

**机动时仍须检查各组余量。** 例如在 +60° 的合成算例中，另加 $T_x=-mgd/4=-15.8922$ N·m，第二组 $z$ 分力变为零而 $y$ 为负，α 触限。裁剪产生约 0.395 N 的 $z$ 力残差和 −0.320 N·m 的横滚力矩残差。此例只说明力矩会改变单组可达方向，不能当作当次实飞机动数据或操作限值。

## 4. WSL 中的非线性有界分配

以下依据 [M0 基线](baseline_manifest.md) 中的外部 PX4 v1.16.2 和 Dragonfly 共用补丁。`src/modules/mc_pos_control/PositionControl/PositionControl.cpp` 第 209–217、283–286 行已在矢量模式下完成重力和尺度换算及 NED→FRD 旋转。`src/lib/control_allocation/control_allocation/ControlAllocationDragonfly.cpp` 第 47–68、78–86 行读入模型参数并转为 FLU（前、左、上）。

令 $D=\operatorname{diag}(1,-1,-1)$，$u_F,u_\tau$ 为归一化 FRD 输入，$m,a_s,\omega_s$ 分别取 `DF_MASS`、`DF_ACC`、`DF_RATE`，其中 $\omega_s$ 表示角加速度尺度。$I_L,c_L$ 为 FLU 下的质心惯量和质心偏移。求解器的需求为

$$
F_L=m a_s D u_F,\qquad
\tau_{O,L}=I_L(\omega_s D u_\tau)+c_L\times F_L .
$$

若惯量有非零惯性积，不能按三轴独立乘常数来还原力矩。变换为 FRD 惯量时应使用 $I_B=D I_L D^T$。惯量、质心与力的参考点必须对应同一构型。PX4 已平移至几何原点，外部给定绕质心力矩时不得重复补偿。

### 4.1 分桨、间距与反扭矩

同目录 `DragonflyAllocation.hpp` 第 59–96 行按 $k=0,1,2$、$\psi_k=2k\pi/3$ 定义每组局部旋转 $Q_k=R_z(\psi_k)R_x(\theta_k)R_y(\phi_k)$。令 $u_k=Q_k e_3$ 为 FLU 中的推力方向，$p_k$ 为组中心，$\ell$ 为组内间距，$h_r$ 为桨毂偏移，$\epsilon=\pm1$ 为两侧标记。对单桨推力大小 $t_{k\epsilon}$，有

$$
p_{k\epsilon}=p_k+Q_k(0,\epsilon\ell/2,h_r)^T,\qquad
w_{O,L}=\sum_{k,\epsilon}t_{k\epsilon}
\begin{bmatrix}
u_k\\p_{k\epsilon}\times u_k-\epsilon\,\kappa u_k
\end{bmatrix}.
$$

$\kappa$ 是反扭矩与推力之比。两桨推力相等时，左右偏置的力矩和两个反扭矩分别抵消，沿推力轴的桨毂偏移不产生额外力矩。若同组推力不等，还会产生

$$
(t_{k+}-t_{k-})\left[(Q_k(0,\ell/2,0)^T)\times u_k-\kappa u_k\right].
$$

因此仅知道组力之和无法还原所有力矩。WSL 的组方位、局部轴序和零位也不同，不能只变换 FRD/FLU 的符号就复用桌面片段的舵角。

[远端仿真基线](https://github.com/Xrain118/Dragonfly/blob/8a272e61b05e95f82e57468e46fb77cfe6c01432/src/dragonfly_flight/config/px4_vector/README.md)将位置环的期望横滚、俯仰固定为零，移除了桌面版 AUX 横滚映射。其两轴限位均为 ±90°，所以每个桨在 FLU 的竖直分量 $u_{k,z}=\cos\theta_k\cos\phi_k\ge0$。各桨推力非负，故合力在 FRD 中满足 $F_z\le0$，无法提供倒飞悬停需要的 $F_z>0$。这是该仿真构型的必要方向条件，不能用于否定第 3.3 节的原版构型。即使满足此条件，也须再检查力矩、幅值和速率。

### 4.2 动态约束与反馈

`DragonflyAllocation.hpp` 第 196–267 行以六个单桨推力和六个倾角为变量，构造 $6\times12$ 局部雅可比，最多进行三轮线性化，用带正则项的加权有界最小二乘逼近目标。每个桨满足 $0\le t\le t_{\max}$。每个倾角同时受绝对角和速率限制，

$$
\max(-\theta_{\max},\theta_{\rm prev}-v_{\max}\Delta t)\le\theta\le
\min(\theta_{\max},\theta_{\rm prev}+v_{\max}\Delta t).
$$

桌面静态脚本没有速度状态，不覆盖这些约束。即使某一目标稳态可达，在一个控制周期内也可能不可达。两桨均无推力时，该组改变倾角对即时合力的一阶影响消失。不能把理想点力矩阵的秩直接套到当前雅可比。

`ControlAllocationDragonfly.cpp` 第 104–127 行从裁剪后的执行器设定值还原推力与倾角，重算 $\hat F_L,\hat\tau_{O,L}$，扣除 $c_L\times\hat F_L$，再经逆惯量和尺度换回归一化 FRD。`src/modules/control_allocator/ControlAllocator.cpp` 第 394–405、458–467、607–636 行显示，力矩更新触发分配，推力使用缓存最新值，状态发布间隔至少 5 ms。`ControlAllocatorStatus` 给出归一化的目标减分配量，只有发布时间，没有两条指令对应的联合样本标识。收到残差不能证明两条设定值来自同一拍，也不能证明推力或倾角已在实物上达到目标。

## 5. 复现与判读

在 WSL 仓库根目录运行。脚本只需 Python 3 和 NumPy，测试另需 pytest。脚本不启动 ROS，不读取飞控，不输出电机或舵机通道。

```bash
python3 tools/verify_dragonfly_allocation.py --case all
python3 tools/verify_dragonfly_allocation.py --case beta-limit --json
python3 tools/verify_dragonfly_allocation.py --force-frd 0 0 -77.9895 --torque-frd 2.43 0 0 --json
python3 tools/verify_dragonfly_allocation.py --force-frd 6 -9 -72 --torque-frd 1 -2 0.3 --com-frd 0.05 -0.07 0.03
python3 tools/verify_dragonfly_allocation.py --force-frd 15.99 0 -60 --attitude-wxyz 0.7071067812 0 0.7071067812 0 --json
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test/test_dragonfly_allocation.py
```

自定义 `--force-frd` 和 `--torque-frd` 时 JSON 的键为 `custom`。`--com-frd` 的方向为 $O$ 到 $C$，`--arm-m` 仅改变点力半径。最后一个算例将机头转向 NED 上方。虽然 $F_z=-60$ N，推力对应的 NED 加速度分量只有 $-15.99/8=-1.99875$ m/s²，因而触发低推力锁定。

| 默认案例 | 预期结果 |
|---|---|
| `hover`、`lateral` | 理想分力与伪逆一致，静态六维残差仅有浮点误差。悬停时每组 $F_z=-25.9965$ N。 |
| `alpha-limit` | 第二组单轴角被裁剪，$z$ 力残差约 −0.233 N，横滚力矩残差约 0.188 N·m。 |
| `beta-limit` | 目标 $(100,0,-40)$ N，三组同时达到双轴角限幅，力残差约 $(23.842,0,36.158)$ N。 |
| `thrust-limit` | 目标 $-240$ N，裁剪后 $-222$ N，残差 $-18$ N。此例只考察单桨截断，超出片段 196 N 的归一化单位尺度。 |
| `low-thrust` | 方向被锁定，原水平力需求未能实现。 |
| `singular` | 第二组为非零纯 $x$ 分力，正常反解不唯一，`achieved_frd` 和 `residual_frd` 为 `null`。 |

先检查 `pinv_max_error_n` 和 `ideal_closure_error_frd`，前者比较解析分力与伪逆，后者对保护后目标做理想回代。再看 `low_thrust`、`singular`、各组 `*_limited` 和 `residual_frd`。脚本成功退出表示计算和代数核对完成，包含故意饱和和奇异的测试案例，不构成实机、SITL 或 HIL 验收。
