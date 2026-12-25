#!/usr/bin/env python3
"""离线核对桌面三臂分配片段的静态几何、截断和六维残差。只计算组力，不生成执行器通道。

输入为推力（不含重力）和绕质心的力矩，均使用 FRD。默认悬停按研制报告
7.95 kg 估算。旧片段的 8 kg 只用于反推其 NED 加速度判据。质心偏移为扩展
试算项，默认零。该模型未计入反扭矩、舵机动态或实测标定，不能代替 PX4 分配反馈。
"""

import argparse
import json
import math

import numpy as np


HOVER_N = 7.95 * 9.81
REFERENCE_MASS_KG = 8.0
REFERENCE_PI = 3.1416  # 与片段常量一致，包括低推力锁定时的微小角度误差
INSTALLATION = np.array([1., 1., -1.])  # 第三组的单轴安装方向反转
CASES = {
    "hover": (0, 0, -HOVER_N), "lateral": (12, 6, -HOVER_N),
    "alpha-limit": (0, -40, -30), "beta-limit": (100, 0, -40),
    "thrust-limit": (0, 0, -240), "low-thrust": (9, 6, -8),
    "singular": (3, 0, -30),
}


def _vector(values, size=3):
    v = np.asarray(values, dtype=float)
    if v.shape != (size,) or not np.isfinite(v).all():
        raise ValueError(f"需要 {size} 个有限数值")
    return v


def _ned_down_in_frd(q):
    """Hamilton 四元数对应的 FRD→NED 旋转矩阵第三行。"""
    w, x, y, z = _vector(q, 4)
    if not math.isclose(math.hypot(w, x, y, z), 1., abs_tol=1e-6):
        raise ValueError("姿态须为单位四元数 wxyz")
    down = np.array([2*(x*z - w*y), 2*(y*z + w*x), w*w - x*x - y*y + z*z])
    return down / np.linalg.norm(down)


def _split(force, torque, com, arm):
    """由片段系数反推的三臂点力几何，独立用质心处的 6×9 矩阵核对最小范数解。"""
    if not math.isfinite(arm) or arm <= 0:
        raise ValueError("力臂必须为有限正值")
    h = math.sqrt(3) / 2
    positions = arm * np.array([[h, .5, 0], [0, -1, 0], [-h, .5, 0]])
    offsets = positions - com
    # 每一列对应一个独立单位分力，力矩均按 (r_i - c) × f_i 回代。
    axes = np.tile(np.eye(3), (3, 1))
    matrix = np.vstack([axes.T, np.cross(offsets.repeat(3, axis=0), axes).T])
    if np.linalg.matrix_rank(matrix) != 6:
        raise ValueError("三臂分配矩阵秩不足")
    tx, ty, tz = torque + np.cross(com, force)
    x, y = positions[:, 0], positions[:, 1]
    groups = force / 3 + np.column_stack(
        [-y * tz, x * tz, 2 * (y * tx - x * ty)]) / (3 * arm**2)
    target = np.r_[force, torque]
    pseudo = np.linalg.pinv(matrix) @ target
    error = groups.ravel() - pseudo
    closure = matrix @ groups.ravel() - target
    if not (np.allclose(groups.ravel(), pseudo, atol=1e-9, rtol=1e-10)
            and np.allclose(matrix @ groups.ravel(), target, atol=1e-9, rtol=1e-10)):
        raise ValueError("解析分力与伪逆或质心回代不符")
    return groups, matrix, float(np.max(np.abs(error))), closure


def _limit(groups, low_thrust):
    """只还原截断后的静态组力。轴向奇异且仍需倾转时，不为 atan2(0,0) 猜方向。"""
    x, y, z = groups.T
    yz = np.hypot(y, z)
    magnitude = np.hypot(x, yz)
    singular = (yz <= 1e-12 * np.maximum(1., magnitude)) & (magnitude > 0.)
    alpha = np.arctan2(z, y)
    beta = np.arctan2(-x, yz)
    if low_thrust:
        alpha.fill(-REFERENCE_PI / 2)
        beta.fill(0.)
    # 在安装坐标中限幅，回代物理方向时撤销第三组反号。
    installed = INSTALLATION * alpha
    alpha_max = REFERENCE_PI * 179 / 180
    beta_max = REFERENCE_PI / 4  # ±135° 为编码满量程，实际截断在 ±45°
    a = np.clip(installed, -alpha_max, alpha_max)
    b = np.clip(beta, -beta_max, beta_max)
    thrust = np.minimum(magnitude, 2 * 37.)  # 片段假设同组两个旋翼等分
    flags = {
        "alpha_limited": (a != installed).tolist(),
        "beta_limited": (b != beta).tolist(),
        "thrust_limited": (thrust != magnitude).tolist(),
        "singular": singular.tolist(),
    }
    if not low_thrust and singular.any():
        return None, flags
    physical = INSTALLATION * a
    flags["installed_alpha_rad"] = a.tolist()
    directions = np.column_stack(
        [-np.sin(b), np.cos(b) * np.cos(physical), np.cos(b) * np.sin(physical)])
    return thrust[:, None] * directions, flags


def analyze(force_frd, torque_frd=(0., 0., 0.), *, com_frd=(0., 0., 0.),
            arm_m=.81, attitude_wxyz=(1., 0., 0., 0.)):
    """返回 FRD 物理量和诊断。六维量顺序为 Fx,Fy,Fz [N], Tx,Ty,Tz [N·m]。"""
    force, torque, com = map(_vector, (force_frd, torque_frd, com_frd))
    down = _ned_down_in_frd(attitude_wxyz)
    # 片段在转到 FRD 前裁去正 NED z。下式等价于 Rᵀ diag(1,1,0) R 作用于力。
    down_force = force @ down
    protected = force - max(0., down_force) * down
    az = min(0., float(down_force) / REFERENCE_MASS_KG)
    low = -az < 2.0
    groups, matrix, pinv_error, closure = _split(protected, torque, com, arm_m)
    limited, flags = _limit(groups, low)
    target = np.r_[force, torque]
    achieved = None if limited is None else matrix @ limited.ravel()
    return {
        "arm_m": arm_m, "com_frd_m": com.tolist(),
        "target_frd": target.tolist(), "protected_force_frd_n": protected.tolist(),
        "reference_az_ned_m_s2": az, "low_thrust": low,
        "ideal_groups_frd_n": groups.tolist(), "pinv_max_error_n": pinv_error,
        "ideal_closure_error_frd": closure.tolist(), **flags,
        "limited_groups_frd_n": None if limited is None else limited.tolist(),
        "achieved_frd": None if achieved is None else achieved.tolist(),
        "residual_frd": None if achieved is None else (target - achieved).tolist(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=(*CASES, "all"), default="hover")
    parser.add_argument("--arm-m", type=float, default=.81, help="片段参考臂长，m")
    parser.add_argument("--com-frd", type=float, nargs=3, default=(0., 0., 0.),
                        help="几何中心指向质心的 FRD 位移，m")
    parser.add_argument("--attitude-wxyz", type=float, nargs=4, default=(1., 0., 0., 0.),
                        help="FRD→NED 单位四元数 w x y z")
    parser.add_argument("--force-frd", type=float, nargs=3, help="自定义合力，N")
    parser.add_argument("--torque-frd", type=float, nargs=3, help="自定义质心力矩，N·m")
    parser.add_argument("--json", action="store_true", help="以 JSON 对象按案例名称输出")
    args = parser.parse_args()
    custom = args.force_frd is not None or args.torque_frd is not None
    if custom and args.case != "hover":
        parser.error("自定义力或力矩不能与其他案例混用")
    results = {}
    for name in CASES if args.case == "all" else [args.case]:
        # 这两个案例用横滚力矩抵消第二组的竖直分力。
        torque = (-15 * args.arm_m, 0, 0) if name in ("alpha-limit", "singular") else (0, 0, 0)
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                result = analyze(args.force_frd or CASES[name], args.torque_frd or torque,
                                 com_frd=args.com_frd, arm_m=args.arm_m,
                                 attitude_wxyz=args.attitude_wxyz)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError) as exc:
            parser.error(str(exc))
        results["custom" if custom else name] = result
    if args.json:
        print(json.dumps(results, indent=2, allow_nan=False))
    else:
        print("桌面片段离线模型，六维残差 = 目标 − 回代，FRD 合力 [N]、质心力矩 [N·m]")
        for name, result in results.items():
            residual = result["residual_frd"]
            values = "方向奇异，残差未定义" if residual is None else np.round(residual, 7)
            print(f"{name}  伪逆误差 {result['pinv_max_error_n']:.2e} N  残差 {values}")


if __name__ == "__main__":
    main()
