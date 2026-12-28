# 输入格式、单位和假设

## 记录约定

统一世界 NED、机体 FRD。桨轴、传感器位置相对装齐载荷的整机质心，向前、向右、向下为正。四元数按 wxyz 表示 FRD 到 NED。俯视逆时针为 CCW，对应 PX4 正 KM，机身反作用力矩绕正 z。质量 kg，位置 m，惯量 kg·m²，力 N，力矩 N·m，时间 s，转速 rad/s，电压 V，电流 A，功率 W。原生日志和 P1 时限按接口保留整数 μs。所有指令比例均无量纲。

`raw.json` 保存输入路径、SHA-256、工作表编号行、单元格值及 xlrd 类型、该段表头。公式只可读取 BIFF 缓存结果，不计算公式、不执行宏、不打开附件。`si.json` 按编号或“编号.分量”索引。每项含 value、unit、source、record、estimated、error_si，后两项未知记 null。附加证据 JSON 按同一索引给出 source、estimated、error_si，端点歧义时提供 unit。error_si 为非负绝对误差，向量可按分量记录。来源缺失时保留工作簿路径和单元格，列入待补。不要将建议精度当成实测误差。空白、缺号与拒收项入 missing.csv，实测 0 在允许范围内保留。附件路径相对工作簿且不能越出其目录。

| 编号 | 内容和换算 |
|---|---|
| A01，A02–03，A04–06 | g×0.001，mm×0.001。两条对角线独立保留。偏移参考为表中对角交点和平均桨盘平面 |
| A07a–d，A08，A09a–b | 安装说明、角度×π/180、IMU 与 GPS 的 x/y/z |
| A10a–c，A11a–d，A12a–b | 型号、KV×π/30 得 rad/s/V、磁极数，直径及螺距 in×0.0254、叶片数、额定 A |
| A13a–e，A14a–d，A15 | 协议、有效端点、怠速与上锁值。μs×1e−6 或码值，百分数÷100。电池串数、容量 mAh×3.6 得库仑、倍率 C÷3600 得 s⁻¹，静置 V |
| A16–17，A20–21 | 力效表和俯视图文件名，电源测量设备、载荷与装机版本 |
| A18a–d，A19a–d | 顺序前右、后左、前左、后右。motor 1–4，rotor 0–3，port、prop、spin，x/y/z 与 ax/ay/az。端口与快照比较时用 PWM_MAIN_FUNC1 等完整键 |
| B00a–b，P01–12 | 条件、油门定义。drive 百分数÷100，thrust gf×0.00980665，omega rpm×π/30，current、voltage、power、reaction |
| B01–03，B04a–d | Jxx、Jyy、Jzz、Jxy、Jxz、Jyz 及附件。矩阵元素有符号，缺任何独立项都不补零。kg·mm²×1e−6，g·cm²×1e−7，g·mm²×1e−9 |
| C01–18 | mass、x/y/z、dimensions、shape。尺寸按乘号或空格分隔。不同形状的参数见下文 |
| B05–10 | 最大、持续推力，推力斜率，悬停反扭矩、力矩推力比、效率，响应 ms×0.001，反馈与 Hz |
| B11–13，B14a–e | h、负载 V、A。分电量窗口含 charge、voltage、current、hover、start、end、note。表内起止秒相对原日志开头，命令行窗口另用源时钟绝对 μs |
| B15，B16a–e，B17–21 | 时延、原始日志与对应配置、环境，电流、倾角、上升加速度、三轴角加速度和其他限制 |

完整字段清单见 [excel.py](excel.py) 的 GROUP、LAYOUT、UNITS。多值行沿用当前模板列含义，编号在 B 列，不能仅移动列而不调整表头。未装 GPS、可替代的 CAD 与部件清单、已有附件的曲线和选填限制不要求全部填写。

## 离线分析 JSON

[quad.json](fixtures/quad.json) 是可运行样例，仅限合成。分析 JSON 可包含 kind、source、estimated、errors、mass_kg、hover、parts、cad、motors、curve、points、trim。未提供时按工作簿已有的 A01、B11、A18/19、P 行取值。重复的整机质量和 h 必须一致，电机及曲线只允许一个来源。输入参数与输出估算的溯源见 analysis_input.json、analysis.json、estimates.json。未知误差保留 null，不能以此通过实机校验。

**坐标和惯量**

- cad.matrix 是完整 3×3 矩阵，cad.convention 取 matrix 或 products。后者指正积分惯性积，转换时翻转非对角号。about 为 cg 或 origin。origin 须给 mass_kg 和 cg_from_origin_m，先减去平行轴项。to_frd 是从 CAD 到 FRD 的正交旋转矩阵，行列式为 +1，变换为 R J Rᵀ。坐标轴是左手系时先在 CAD 侧明确改为右手系。只支持导出的数值矩阵，不解析原生 CAD 工程。
- parts 每项指定 mass、position、shape。point 忽略自身惯量，box 使用三边，plate 使用面内两边，cylinder 使用半径和高度，轴为局部 z。除 point 外需 dimensions 和 to_frd。使用 C 行时可以给 component_models，以 C 编号映射到形状、旋转和必要的尺寸解释。不得直接把圆柱直径当半径。
- 各部件位置共用参考点，计算质量加权中心，再累加旋转后的自身惯量与 m[(rᵀr)I−rrᵀ]。C 行若已相对实测质心，输出中心是闭合误差。D0 的 cg_frd_m 以四桨轴安装平面几何中心为原点，须核实 A04–06 参考与之重合或做基准转换。偏心或非等长对角线不能擅自取平均形成 D0 的 diagonal_m。
- 输出主惯量、三角裕量、归一化非对角耦合、Frobenius 相对误差、忽略耦合对纯外力矩角加速度的相对误差上界。部件逐项提供 bounds 下同形状的 mass、position、dimensions 绝对半宽后，独立均匀扰动 1000 次，给出质量、质心三项、矩阵行优先九项的 2.5% 与 97.5% 分位。方向误差、漏件和模型偏差不在区间内。

**动力与分配**

- points 可由实测记录或官方表按 P 行 SI 字段转录，保留 record。curve.kind 为 measured、official 或 synthetic_test_only，source 指向原件和工况。每点须有 drive、thrust、voltage。按电压精确分组，同组共用一条曲线时明确确认四套动力相同，否则填写 rotor 0–3 并提供每路完整曲线。记录电压不同且未定义稳压分组的零散数据不能拼接。
- curve.domain 为 signal 时，low、idle、high 与 drive 同量纲，x=(drive−idle)/(high−idle)，低于怠速的上锁数据应单独保留。effective 时 x 已归一到有效区间。allocator 表示原生电机推力指令，须提供记录时的 recorded_factor 反解 x。额定百分比若含怠速以下区间，先核实 B00b，再用 signal 和同尺度端点。
- 用怠速、有效上限及至少一个中间点拟合 F(x)=F₀+(F₁−F₀)[(1−a)x+a x²]，a 限制在 [0,1]。报告原始最小二乘解、边界警告、残差及 RMSE。至少三个内部样本且未越界才给出固定端点条件下 2000 次残差自助抽样的 95% 区间，不包含仪器系统误差。
- reaction 是单桨反扭矩绝对值，也可用 power_type=shaft 且 omega>0 的 P/ω。电输入功率和 V×A 不代替轴功率。至少三种驱动点拟合二次反扭矩，或提供有 reaction_record 的 reaction_ratio_m。缺证据、工作点不在反扭矩区间内部时保持未知。
- u 为分配器指令，b 为快照 THR_MDL_FAC。解 u=(1−b)x+b x²，并用 dx/du=1/(1−b+2bx) 计算单桨斜率。正集体量 h=−thrust.z，重力 9.80665。对称 X 架的割线 D_T=mg/h，局部 D_R=D_P=L F′(h)，D_Y=4 Q′(h)。L 是对角轴距。不能用单桨静推力上限直接替代局部导数。
- motors 按 Rotor 排序，每项含 motor、rotor、pos、axis、spin 和可选 port。使用快照的混控矩阵 B，取 R、P、Y、−Z 四列。u=B[trim_R,trim_P,trim_Y,h]ᵀ。trim 省略表示仅评估零力矩命令。每路力导数为轴向乘 F′，矩导数为 r×力导数−旋向符号×轴向×Q′。左乘 B 得 R、P、Y、向上总力的 4×4 雅可比，末行末列是局部导数，另报 D_T。倾斜轴缺反扭矩时受影响的行也留空。
- PX4 分配复现使用 float 弱行判断和真实 ControlAllocationPseudoInverse，另做 SVD 对照。滚俯用非零计数除二的共同最大范数，偏航用正最大值，推力按非零绝对值均值，混控小项小于 0.001 清零。只报告线性余量及越界，不模拟饱和后的去饱和策略。5% 交叉项、力平衡和余量提示为离线筛查经验值，独立于源码 0.05 弱行门限。

## P1 测量包

顶层仅用于离线归档。kind 取 measurement。hardware 原样遵循 D0 schema 1，提交时去掉 parameter_set_sha256，identity 为 measured_frd，source 以 measurement: 开头，version 和 accuracy 均须有效。按 D0 约定浮点写为 JSON double，时限写整数。sources 是按硬件数值键索引的映射，骨架见 required.json。每项填写与硬件表相同的 value、unit、来源 source、原始位置 record、estimated、同形状绝对误差 error、包内相对文件名 file 和该文件 sha256。只允许有实测依据、已经确认的值。未知或估算项保留在离线报告。源文件校验不能证明记录真实。

VALIDATED 另需 validation.reviewer、validation.digest 和布尔 validation.software_pass，指向同一已复核 P1 摘要。摘要直接调用 D0 hardware_digest，C++ 读取 ROS 生效参数复核。无标定模板保留 unset。水印按身份、版本和摘要前 12 位拼接。未知键、负尺度、非物理惯量、非法时限和测试身份被拒。该状态不授予运行或飞行许可。

## 日志

只读 ULog 实例 0，ROS 2 bag 目录使用实际 .msg 反序列化。事件 CSV 行按接收顺序，列 topic 使用 [streams.py](streams.py) 的 TYPES 键，timestamp、timestamp_sample、可选 receipt_us 为同域 μs，数组展开为 xyz[0] 等，布尔用 0/1。receipt_us 是离线元数据。ULog 与无接收时刻的 CSV 以发布时间近似接收时间。另识别项目 position_eso_v1.csv、attitude_eso_v1.csv 和 wrench_audit.csv。仿真外力矩由 ENU 经姿态转入 FLU 再转换 FRD，不能充当原生力矩指令。

P1 bag 按 DDS 对时两次建信、RTT 和偏差筛选。仿真 bag 使用同一仿真时钟，不能用录包墙钟减源时间。仅选不晚于测量的历史输入，检查时龄、配对窗、复位和 dt，RK4 沿用前次测量及输入。NED 已知加速度为 g e_z + R(q) F/m，FRD 已知角加速度为 J⁻¹(τ−ω×Jω)。估计创新为 y−状态，变增益与 D0 的 sech 公式一致。

悬停仅在指定窗口、机体 z 轴向下投影大于 0.996、速度范数小于 0.3 m/s 且至少十个合格正推力样本时取中位数。仍需人工确认稳态、离地及无外力。PSD 使用连续段插值、去均值和 Hann 窗。响应时延仅为相关峰，滤波时延未知则不扣除。残差包括外扰与测量噪声，电压相关性不证明因果。没有独立激励、同步或原始执行器证据时不宣称完成系统辨识。


## D1.1 误差传播

误差输入均为非负、有限的绝对半宽。0 表示明确指定该量固定，缺失为未知。模型可直接含 errors 映射。solve 也可通过 --errors 提供含 kind、source 和 errors 的独立 JSON，要求身份一致，两个来源不得重复。[合成半宽示例](fixtures/quad_errors.json) 不代表仪器实测精度。

| errors 键 | 单位与形状 | 对应证据 |
|---|---|---|
| mass_kg、hover | kg、无量纲，各为标量 | A01、B11 |
| pos_m、common_cg_m | m，4×3 和三分量 | 按 Rotor 0–3 排列的电机位置独立误差和可选公共质心偏移误差，位置可读取 A19 |
| thrust_N、reaction_Nm | N、N·m，标量 | 每个 P 点独立抽样，表内逐点 error_si 优先 |
| power_W、omega_rad_s | W、rad/s，标量 | 仅对由机械轴功率和正转速得到的反扭矩生效 |
| common_thrust_scale、reaction_ratio_m | 相对比例、m，标量 | 可选共用推力秤比例误差，或使用有依据的力矩推力比时的误差 |
| inertia_kg_m2 | kg·m²，六分量 xx、yy、zz、xy、xz、yz | B01–04 或已转换到质心 FRD 的 CAD 张量误差。两者同时存在时对应表内张量 |

A01、B11、A19 和表内惯量的完整误差记录由 si.json 读取，与模型重复且不一致时拒绝。C 行的质量、位置、尺寸半宽可直接传给部件模型。若重释尺寸（如直径改为半径），应在模型中重新给定尺寸和变换后的 bounds.dimensions。部件位置误差为三个分量，尺寸误差与输入同形状。未填齐整套部件误差时不推测未知项。

- thrust.range_si 按 m 与 h 的矩形误差范围给出 D_T 精确上下界。error_si 是偏离标称值较大的一侧。standard_linearized_si 使用独立均匀误差的一阶近似。D_T/m 复用同一次称重，质量消去，不能再把质量误差叠加一次。
- 对动力每个电压独立分析 1000 次，每次重新拟合推力和反扭矩、应用实际混控矩阵并重算工作点。全机共用的称重、悬停指令、同型曲线与共模偏差每轮只抽一次。误差来源的其余分量按独立均匀分布处理。相同随机种子供复现，不用于推断跨电压协方差。
- operating_points 的 columns 与 marginal_95 一一对应，单位依次为 N/单位、三个 N·m/单位、N、无量纲余量、无量纲拟合系数。每列是 2.5% 和 97.5% 分位，非多轴同时覆盖保证。covariance_columns 指明协方差行列。反扭矩或其误差不完整时，受影响行没有误差区间。rejected 记录每类失败次数，只要出现非法抽样就不报告该工况的抽样区间。boundary_samples 单列受约束拟合触边次数。
- 部件的 mass_cg_tensor_covariance 顺序为质量、质心 xyz、张量行优先九项。mass_delta_range_kg 用部件和整机质量半宽之和给保守区间。完整惯量输入每个非对角项只抽一次并镜像，对非物理样本计数，存在失败时不发布主惯量分位区间。
- 结论以固定轴向、驱动定义及端点、工况电压、快照、控制配平和已给定的模型形状为条件。共模项仅包含显式提供的误差来源。模型形式、漏件、姿态安装和温漂等未建模误差不能解释为零。曲线残差自助法的区间与上述测量传播分开报告，不直接相加。


## M9-D2

`sensitivity` 的内部数组只用于向 D0 数值内核传值。标定字段复用 P1，扫描项名称只出现在分析表中。x500 历史参数由已有的 simulation() 映射，合成参数使用 D0 测试夹具。两者均不能作为实机输入。

|输出|含义|
|---|---|
|study.json|源文件 SHA-256、测试水印、样本数与初始化数、未扰动基线、阶段边界、局部奇异值和数值秩。基线逐列最大绝对差按 known、innovation、disturbance 各 xyz 排列。合成无历史对照时为 null|
|sweep.csv|dataset、channel、window、case、step、样本数 n、单位及变化量。时间窗以 PX4 或合成样本微秒计，左闭右开。all 含整个序列|
|ranking_5pct.csv|在同一数据、阶段和通道内，对单因素取 ±0.05 两侧中扰动 RMS 较大者，降序排列。零激励下并列顺序无物理意义|
|rejected.csv|无法满足惯量或悬停约束的点及原因，不插补|
|static_budget.csv|水平静止、模型误差单独存在时的解析边界。low 和 high 均为有符号相对偏差|
|example_grid.csv|激励段示例 RMS 预算。由小到大同时检查正负两点，遇超预算或物理约束失败即停。空值表示首档未通过，grid_end 表示已到扫描上限|
|synthetic_voltage.csv|固定高电压平衡指令的推力减重量 N，重新平衡后沿用高电压推力分母的向下等效偏差 m/s²，以及各电压下的分母|
|synthetic_cg.csv|正向水平质心偏移以 mm 展示，计算时乘 0.001 转 m。输出力矩模 N·m 和未配平角加速度 rad/s²|
|manifest.json|输出文件相对路径及 SHA-256，不含清单自身|

- `known` 与 `disturbance` 的单位跟随 unit，分别为 NED 的 m/s² 或 FRD 的 rad/s²。`innovation` 跟随 innovation_unit，分别为 m/s 或 rad/s。扫描表均先逐样本作候选减基线，再对向量模求 rms、p95、max。mean_x 等保留符号，rms_x 等只统计对应轴。study.json 的 baseline.by_window 直接统计基线原值。
- step 为无量纲数，0.05 表示 5%。mass_kg 对应质量，D_T 对应 thrust_n_per_unit，D_R/P/Y 对应 torque_nm_per_unit 三分量。hover_h 令 D_T 除以 1+step。mass_and_D_T 同比缩放两者，opposed_mass_D_T 令质量乘 1−step 且 D_T 乘 1+step。
- Jxx、Jyy、Jzz 分别扰动 inertia_cg_frd_kg_m2 的主对角线。Jxy、Jxz、Jyz 同时对两个对称元素加 step × √(Jii Jjj)，允许原值为零。J_all 同比缩放完整惯量，J_and_torque 同步缩放惯量和三个力矩分母。diagonal_only 显式去除已知非对角项。timing_70 仅替换历史 70 条配对。后两项没有 step。
- 示例预算与扫描步长均由分析者设定，不能解释为仪器精度、统计置信区间或控制门限。
