"""Tri 11002 的离线量纲换算与分段参考。无 ROS、无执行器接口。"""

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .control import (position_control_config_from_paper, position_control_force,
                      position_error_terms, _rotation_matrix)
from .envelope import envelope, preset_trajectory, preset_trajectory_dot, preset_trajectory_ddot
from .equations import GRAVITY_M_S2
from .eso import PositionEso, position_eso_config_from_paper, _readonly_vector


# TriVectorConfig.hpp、ControlAllocationTriVector.cpp。8 kg 只参与指令换算。
ACCEL_SCALE = 24.5
ALLOCATOR_MASS = 8.0
TORQUE_SCALE = (38.0, 38.0, 25.0)


def native_inputs(thrust_ned, torque_frd):
    """原生归一化量 → 位置已知输入和机体系力矩。残差不进入计算。"""
    thrust = _readonly_vector(thrust_ned, "thrust_ned")
    torque = _readonly_vector(torque_frd, "torque_frd")
    if np.any(np.abs(thrust) > 1) or np.any(np.abs(torque) > 1):
        raise ValueError("原生归一化量越界")
    acceleration = ACCEL_SCALE * thrust
    acceleration[2] = GRAVITY_M_S2 + min(acceleration[2], 0.0)
    return acceleration, torque * TORQUE_SCALE


@dataclass(frozen=True)
class Candidate:
    thrust_ned: np.ndarray
    torque_frd: np.ndarray
    force_frd_n: np.ndarray
    outside_unit_range: np.ndarray
    positive_down: bool


def candidate(t_vec_ned_n, torque_frd_nm, rotation_ned_from_frd):
    """式 (9)、(21) 的未裁剪诊断值。只有机体力诊断使用 R 转置。"""
    t = _readonly_vector(t_vec_ned_n, "t_vec_ned_n")
    torque = _readonly_vector(torque_frd_nm, "torque_frd_nm")
    r = _rotation_matrix(rotation_ned_from_frd, "rotation_ned_from_frd")
    thrust = -t / (ALLOCATOR_MASS * ACCEL_SCALE)
    moment = torque / TORQUE_SCALE
    with np.errstate(over="raise", invalid="raise"):
        force = _readonly_vector(-r.T @ t, "force_frd_n")
    return Candidate(thrust, moment, force, np.abs(np.r_[thrust, moment]) > 1,
                     bool(thrust[2] > 0))


def valid_stamp(stamp):
    return (isinstance(stamp, (int, np.integer)) and not isinstance(stamp, bool)
            and 0 < int(stamp) < 2**64)


@dataclass(frozen=True)
class Reference:
    timestamp_us: int
    position_ned_m: np.ndarray
    velocity_ned_m_s: np.ndarray
    acceleration_ned_m_s2: np.ndarray
    yaw_rad: float
    yawspeed_rad_s: float

    def kind(self):
        try:
            p = np.asarray(self.position_ned_m, dtype=np.float64)
            _readonly_vector(self.velocity_ned_m_s, "velocity")
            _readonly_vector(self.acceleration_ned_m_s2, "acceleration")
            angles = np.asarray([self.yaw_rad, self.yawspeed_rad_s], dtype=np.float64)
        except (ValueError, TypeError, OverflowError):
            return "Invalid"
        if (not valid_stamp(self.timestamp_us) or p.shape != (3,) or not np.isfinite(p[2])
                or angles.shape != (2,) or not np.isfinite(angles).all()):
            return "Invalid"
        if np.isnan(p[:2]).all():
            return "HorizontalPositionUnset"
        return "Complete" if np.isfinite(p[:2]).all() else "Invalid"


@dataclass(frozen=True)
class SegmentResult:
    status: str
    values: Optional[dict] = None


class PositionSegments:
    """已配对合成样本。S 为位置采样戳，T 为参考发布戳，均以微秒计。

    外层负责身份、新鲜度、分配健康和重置。此处每个样本含一条新参考，
    不模拟异步 DDS。故障或未锁定即显式清空 ESO 和预设轨迹。
    """

    def __init__(self, paper):
        self.position = paper.position
        self.config = position_control_config_from_paper(paper)
        self.eso = PositionEso(position_eso_config_from_paper(paper, 0.001, 0.150))
        self.last_s = self.last_t = 0
        self.start = None

    def _stop(self, reason):
        self.eso.reset()
        self.start = None
        return SegmentResult(reason)

    def update(self, stamp, reference, position, velocity, thrust_ned, torque_frd):
        if not valid_stamp(stamp) or not valid_stamp(reference.timestamp_us):
            return self._stop("invalid_timestamp")
        s, t = int(stamp), int(reference.timestamp_us)
        if s < self.last_s or t < self.last_t:
            return self._stop("timestamp_regression")
        if s == self.last_s or t == self.last_t:
            return SegmentResult("duplicate")
        self.last_s, self.last_t = s, t
        kind = reference.kind()
        if kind != "Complete":
            return self._stop(kind)
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                return self._evaluate(s, reference, position, velocity, thrust_ned, torque_frd)
        except (ValueError, FloatingPointError, OverflowError):
            return self._stop("invalid_input")

    def _evaluate(self, stamp, ref, position, velocity, thrust, torque):
        p = _readonly_vector(position, "position")
        v = _readonly_vector(velocity, "velocity")
        u, tau = native_inputs(thrust, torque)
        update = self.eso.update(v, u, stamp)
        if not update.valid:
            return self._stop(update.status.value)
        estimate = update.estimate
        if self.start is None:
            self.start = stamp
            self.error0 = p - ref.position_ned_m
            self.rate0 = v - ref.velocity_ned_m_s
        time = (stamp - self.start) / 1e6
        limits = self.position.performance_envelope
        rho = envelope(time, limits.rho_0, limits.rho_inf, limits.l)
        if np.any(np.abs(p - ref.position_ned_m) >= rho):
            return self._stop("outside_envelope")
        args = (time, self.error0, self.rate0, limits.l, self.position.preset_error_trajectory.c)
        beta = preset_trajectory(*args)
        rate = preset_trajectory_dot(*args)
        accel = preset_trajectory_ddot(*args)
        error = position_error_terms(p, v, ref.position_ned_m, ref.velocity_ned_m_s,
                                     beta, rate, self.config.lambda_)
        force = position_control_force(self.config, error, ref.acceleration_ned_m_s2,
                                       accel, estimate.disturbance_hat_ned_m_s2)
        return SegmentResult(update.status.value, dict(
            elapsed_s=time, known_ned_m_s2=u, native_torque_frd_nm=tau,
            h_ned_m_s=estimate.h_v_ned_m_s, innovation_ned_m_s=estimate.innovation_ned_m_s,
            disturbance_hat_ned_m_s2=estimate.disturbance_hat_ned_m_s2,
            rho_m=rho, beta_m=beta, beta_dot_m_s=rate, beta_ddot_m_s2=accel,
            error_m=error.tracking_error_ned_m, z_m=error.z_ned_m,
            z_dot_m_s=error.z_dot_ned_m_s, sliding_m_s=error.sliding_ned_m_s,
            t_vec_ned_n=force))
