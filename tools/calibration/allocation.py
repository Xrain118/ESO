"""Fixed pitch quad. Rows are roll, pitch, yaw, Fx, Fy, Fz in FRD."""

import re
import subprocess
from pathlib import Path

import numpy as np

from .common import PX4, arr, check, load, save, sha, table, write

EPS = np.finfo(np.float32).eps
AXES = [0, 1, 2, 5]


def effectiveness(pos, axis, ct, km):
    p, a = arr(pos, (4, 3)), arr(axis, (4, 3))
    c, k = arr(ct, (4,)), arr(km, (4,))
    norms = np.linalg.norm(a, axis=1)
    unit = a / np.where(norms > EPS, norms, 1)[:, None]
    c[(norms <= EPS) | (abs(c) < EPS)] = 0
    thrust = unit * c[:, None]
    e = np.c_[np.cross(p, thrust) - thrust * k[:, None], thrust].T.astype("f")
    weak = np.max(abs(e), axis=1) <= np.float32(0.05)
    return np.where(weak[:, None], 0, e), weak


def normalized(e):
    # Independent reference (SVD), compared against PX4 float geninv.
    inv = np.linalg.pinv(e.astype(float))

    def rp(col):
        n = np.count_nonzero(abs(col) > 1e-3)
        return np.linalg.norm(col) / np.sqrt(n / 2) if n else 1.0

    scale = np.ones(6)
    scale[:2] = max(rp(inv[:, 0]), rp(inv[:, 1]))
    scale[2] = max(0.0, max(inv[:, 2]))
    for i in (5, 4, 3):
        n = np.count_nonzero(abs(inv[:, i]) > EPS)
        scale[i] = sum(abs(inv[:, i])) / n if n else scale[5]
    inv /= np.where(scale > EPS, scale, 1)
    inv[abs(inv) < 0.001] = 0
    return inv


def allocate(mix, command):
    u = mix @ arr(command, (6,))
    return dict(output=u, margin=np.minimum(u, 1 - u), saturated=bool(np.any((u < 0) | (u > 1))))


def geometry(rows):
    motors = []
    for c in "abcd":
        a = rows.get("A18" + c, {})
        b = rows.get("A19" + c, {})
        if (
            not {"motor", "rotor", "spin"} <= a.keys()
            or not {"x", "y", "z", "ax", "ay", "az"} <= b.keys()
        ):
            return None
        motors.append(dict(**a, pos=[b[k] for k in "xyz"], axis=[b["a" + k] for k in "xyz"]))
    return sorted(motors, key=lambda x: x["rotor"])


def audit(snapshot, out, motors=None, fits=(), hover=None):
    t = load(snapshot)["table"]
    check(
        len(t) == 1830
        and int(t["CA_METHOD"]) == 2
        and int(t["CA_ROTOR_COUNT"]) == 4
        and int(t["CA_AIRFRAME"]) == 0
        and int(t["CA_R_REV"]) == 0,
        "仅支持封板标准四旋翼",
    )

    def rotor(s):
        return np.array([float(t[f"CA_ROTOR{i}_{s}"]) for i in range(4)])

    pos, axis = [np.array([rotor(k + d) for d in "XYZ"]).T for k in "PA"]
    ct, km = rotor("CT"), rotor("KM")
    e, weak = effectiveness(pos, axis, ct, km)
    exe = out / "px4_mixer"
    subprocess.run(["bash", Path(__file__).with_name("build_px4.sh"), PX4, exe], check=True)
    stdout = subprocess.check_output([exe], input=" ".join(map(str, e.ravel())), text=True)
    mix = np.fromstring(stdout, sep=" ").reshape(6, 4).T
    delta = np.max(abs(mix - normalized(e)))
    response = (e @ mix)[np.ix_(AXES, AXES)]
    cross = response - np.diag(response.diagonal())
    rank = int(np.linalg.matrix_rank(e[AXES]))
    ports = [
        [k for k, v in t.items() if re.search(r"_FUNC\d+$", k) and v == str(i + 101)] for i in range(4)
    ]
    spins = ["CCW" if x > 0 else "CW" if x < 0 else None for x in km]
    flags = []
    if not (spins[0] == spins[1] != spins[2] == spins[3]) or None in spins:
        flags.append("标准 X 对角旋向不符，需检查转子顺序")
    if (
        not np.allclose(pos[0] + pos[1], pos[2] + pos[3])
        or np.ptp(np.linalg.norm(pos[:, :2], axis=1)) > 1e-4
    ):
        flags.append("几何不对称或质心偏置")
    if any(len(p) != 1 for p in ports):
        flags.append("未找到四路唯一端口映射，不能确认接线")
    if rank < 4 or np.linalg.matrix_rank(mix[:, AXES]) < 4 or any(weak[AXES]):
        flags.append("有效秩不足或弱控制权清零")
    if (
        np.any(ct <= 0)
        or np.any(np.abs(np.linalg.norm(axis, axis=1) - 1) > 0.001)
        or np.any(axis[:, 2] >= 0)
    ):
        flags.append("CT 或轴向异常")
    if np.any(response.diagonal() <= 0) or np.any(mix[:, 5] >= 0):
        flags.append("力矩或总推力符号异常")
    if delta > 1e-4 or np.max(abs(cross)) > 1e-4 or np.ptp(mix[:, 5]) > 1e-4:
        flags.append("归一化偏差、耦合或悬停分配不对称")
    if motors is None:
        flags.append("缺少实测位置、旋向和轴向，不能由快照推出实际尺寸")
    else:
        for i, m in enumerate(motors):
            if (
                m["rotor"] != i
                or m["motor"] != i + 1
                or m["spin"] != spins[i]
                or not np.allclose(m["axis"], axis[i])
                or not np.allclose(m["pos"], pos[i])
                or m.get("port") not in ports[i]
            ):
                flags.append(f"Rotor {i} 的记录与快照差异，检查几何尺度、旋向和端口")
    fac = float(t["THR_MDL_FAC"])
    if not fits:
        flags.append("无有效曲线，无法判断 THR_MDL_FAC 与实际动力的一致性")
    gaps = [f["factor"] - fac for f in fits]
    if any(abs(g) > 1e-3 for g in gaps):
        flags.append("拟合系数与快照不同，按电压和误差区间复核")
    h = float(t["MPC_THR_HOVER"]) if hover is None else hover
    probe = allocate(mix, [0, 0, 0, 0, 0, -h])
    if probe["saturated"] or min(probe["margin"]) < 0.05:
        flags.append("线性探针余量不足")
    files = [
        "modules/control_allocator/ControlAllocator.cpp",
        "modules/control_allocator/VehicleActuatorEffectiveness/ActuatorEffectivenessRotors.cpp",
        "lib/control_allocation/control_allocation/ControlAllocationPseudoInverse.cpp",
        "lib/matrix/matrix/PseudoInverse.hpp",
        "lib/mixer_module/functions/FunctionMotors.hpp",
    ]
    result = dict(
        snapshot=str(snapshot),
        sha256=sha(snapshot),
        count=len(t),
        px4_sources={p: sha(PX4 / "src" / p) for p in files},
        pos=pos,
        axis=axis,
        ct=ct,
        km=km,
        ports=ports,
        spin=spins,
        effectiveness=e,
        weak=weak,
        mix=mix,
        svd_max_delta=delta,
        rank=rank,
        response=response,
        cross=cross,
        probe_h=h,
        probe=probe,
        factor=fac,
        fit_minus_snapshot=gaps,
        warnings=flags,
    )
    save(out / "audit.json", result)
    differences = []
    for k, v in t.items():
        if k.startswith(
            ("CA_", "PWM_", "DSHOT_", "BAT", "MPC_", "UAVCAN_", "THR_", "MC_AIRMODE", "SYS_")
        ):
            why = (
                "缺实测几何、旋向或力效依据"
                if k.startswith("CA_")
                else "缺同工况复核与精度记录"
                if k.startswith(("THR_", "MPC_", "BAT"))
                else "缺硬件接线、协议或变更依据"
            )
            differences.append([k, v, None, why])
    table(out / "diff.csv", ["参数", "封板值", "候选值", "留空原因"], differences)
    write(
        out / "audit.md",
        f"""# PX4 v1.18.0 封板快照只读审计

共 {len(t)} 项，摘要 {sha(snapshot)}。相关项 {len(differences)} 条见 diff.csv，候选值均留空。
CA_AIRFRAME={t["CA_AIRFRAME"]}，CA_METHOD={t["CA_METHOD"]}，MC_AIRMODE={t["MC_AIRMODE"]}。自动选择顺序去饱和，本次只核算线性未饱和部分。
有效秩 {rank}/4，最大交叉项 {np.max(abs(cross)):.6g}，PX4 与独立 SVD 混控矩阵最大差 {delta:.6g}。
轴序为 R、P、Y、FRD Z，响应对角 {response.diagonal().tolist()}。向上总推力输入为负 Z。
CT {ct.tolist()}，KM {km.tolist()}，俯视旋向推断 {spins}。整行绝对值均不超过 0.05 时清零，六行清零标志 {weak.tolist()}。
线性探针 h={h}（{"快照设定，非实测" if hover is None else "外部分析输入，需核实来源"}），四路输出 {probe["output"].tolist()}，到最近端点余量 {probe["margin"].tolist()}。
THR_MDL_FAC={fac}，拟合减快照 {gaps}。DSHOT_MIN={t["DSHOT_MIN"]}，BAT1_N_CELLS={t["BAT1_N_CELLS"]}，BAT1_CAPACITY={t["BAT1_CAPACITY"]}。参数存在不能证明协议启用。
位置、轴向及全部矩阵见 audit.json。设备状态未经在线核实。

"""
        + "\n".join("- " + s for s in flags),
    )
    return result
