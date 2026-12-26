// 离线逐帧诊断。仅链接已构建的核心与标定加载器，不接入飞控。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

#include "pregme_control/shadow_profile.hpp"
#include "pregme_core/direct_control.hpp"
#include "pregme_core/envelope.hpp"
#include "pregme_core/preset_trajectory.hpp"

namespace
{
using Quat = Eigen::Quaterniond;
using Vec = Eigen::Vector3d;
using pregme::Vector3d;

Vector3d array(const Vec & x) {return {x.x(), x.y(), x.z()};}

pregme::Matrix3dRowMajor matrix(const Quat & q)
{
  pregme::Matrix3dRowMajor value{};
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(value.data()) = q.toRotationMatrix();
  return value;
}

Quat read_q()
{
  double w, x, y, z;
  std::cin >> w >> x >> y >> z;
  Quat q(w, x, y, z);
  if (!(std::abs(q.norm() - 1.) < .001)) {throw std::runtime_error("invalid quaternion");}
  return q.normalized();
}

// 从 a74384f 的 FullController::compute_control_law 提取参考差分，
// 只随 PX4 的独立 q_d 更新。保留原工程截止频率，低速日志另行标记。
struct Reference
{
  std::uint64_t stamp{};
  Quat q{Quat::Identity()};
  Vec rate{Vec::Zero()};
  Vec accel{Vec::Zero()};

  void push(std::uint64_t now, Quat next, double cutoff_hz)
  {
    if (now <= stamp) {throw std::runtime_error("unordered reference");}
    if (stamp) {
      if (next.dot(q) < 0.) {next.coeffs() *= -1.;}
      const double dt = (now - stamp) * 1.e-6;
      const Quat difference = q.conjugate() * next;
      const Eigen::AngleAxisd log(difference);
      const Vec previous_rate = difference.conjugate() * rate;
      const Vec previous_accel = difference.conjugate() * accel;
      const Vec raw_rate = log.axis() * (log.angle() / dt);
      const double alpha = -std::expm1(-2. * std::acos(-1.) * cutoff_hz * dt);
      rate = previous_rate + alpha * (raw_rate - previous_rate);
      accel = previous_accel + alpha * ((rate - previous_rate) / dt - previous_accel);
    }
    q = next;
    stamp = now;
  }
};

struct Channel
{
  pregme::EnvelopeParameters envelope;
  pregme::PresetTrajectoryParameters preset;
  pregme::TrackingGains gains;

  explicit Channel(const YAML::Node & params, const std::string & suffix = "")
  {
    const auto env = params["performance_envelope"];
    envelope.rho_0 = env["rho_0" + suffix].as<Vector3d>();
    envelope.rho_inf = env["rho_inf" + suffix].as<Vector3d>();
    envelope.l.fill(env["l_s_inv"].as<double>());
    preset.l = envelope.l;
    preset.c = params["preset_error_trajectory"]["c"].as<Vector3d>();
    gains = {params["control"]["lambda_diagonal"].as<Vector3d>(),
      params["control"]["k_diagonal"].as<Vector3d>()};
  }

  double sample(double elapsed, const Vector3d & error, pregme::PresetSample & out) const
  {
    Vector3d rho;
    if (!pregme::envelope(envelope, elapsed, rho) ||
      !pregme::preset_trajectory(preset, elapsed, out.beta) ||
      !pregme::preset_trajectory_dot(preset, elapsed, out.beta_dot) ||
      !pregme::preset_trajectory_ddot(preset, elapsed, out.beta_ddot))
    {
      throw std::runtime_error("invalid envelope or preset");
    }
    for (int i = 0; i < 3; ++i) {rho[i] -= std::abs(error[i]);}
    return *std::min_element(rho.begin(), rho.end());
  }
};
}  // namespace

int main(int argc, char ** argv)
try {
  if (argc != 4) {return 2;}
  const std::string dir(argv[1]);
  const auto shadow = pregme_control::load_shadow_profile(dir, "dragonfly_roll300_frd_v1", argv[2]);
  const auto paper = YAML::LoadFile(dir + "/paper_default.yaml");
  const auto cutoff_hz = std::stod(argv[3]);
  if (!(cutoff_hz > 0. && std::isfinite(cutoff_hz))) {return 2;}
  Channel p(paper["position"], "_m"), a(paper["attitude"]);
  const pregme::DirectControlConfig config{shadow.calibration, p.gains, a.gains};
  Reference ref;
  std::uint64_t stamp, tp, ta, p0 = 0, a0 = 0;
  double t;
  char kind;
  std::cin.exceptions(std::ios::badbit | std::ios::failbit);
  std::cout << std::setprecision(15) <<
    "timestamp_us,roll_s,reference_age_ms,attitude_error_deg,position_margin_m,attitude_margin,"
    "fx_n,fy_n,fz_n,tx_nm,ty_nm,tz_nm,u_fx,u_fy,u_fz,u_tx,u_ty,u_tz\n";
  while (std::cin >> kind && kind != 'E') {
    std::cin >> stamp;
    if (kind == 'Q') {
      ref.push(stamp, read_q(), cutoff_hz);
      continue;
    }
    if (kind != 'S') {return 2;}
    std::cin >> t >> tp >> ta;
    if (!ref.stamp || ta < ref.stamp || ta - ref.stamp > shadow.match_tolerance_us) {
      throw std::runtime_error("unmatched reference");
    }
    // 已核验整个机动的 NED 位置目标固定，故其导数和二阶导数均为零。
    pregme::DirectControlSample s{};
    const auto actual = read_q();
    s.rotation_ned_from_frd = matrix(actual);
    s.desired_rotation_ned_from_frd = matrix(ref.q);
    s.desired_omega_rad_s = array(ref.rate);
    s.desired_omega_dot_rad_s2 = array(ref.accel);
    for (auto v : {&s.position_error_ned_m, &s.velocity_error_ned_m_s, &s.omega_frd_rad_s,
      &s.disturbance_ned_m_s2, &s.disturbance_frd_rad_s2})
    {
      for (auto & x : *v) {std::cin >> x;}
    }
    // 使用核心计算的相对误差和导数初始化预设轨迹。初次求值仅取运动学结果。
    const auto kinematics = pregme::evaluate_direct_control(config, s);
    if (!kinematics) {throw std::runtime_error("relative attitude rejected");}
    if (!p0) {
      p0 = tp;
      a0 = ta;
      p.preset.beta_0 = s.position_error_ned_m;
      p.preset.beta_dot_0 = s.velocity_error_ned_m_s;
      a.preset.beta_0 = kinematics->quaternion_vector;
      a.preset.beta_dot_0 = kinematics->quaternion_vector_dot;
    }
    const double pm = p.sample((tp - p0) * 1.e-6, s.position_error_ned_m, s.position_preset);
    const double am = a.sample((ta - a0) * 1.e-6, kinematics->quaternion_vector, s.attitude_preset);
    const auto r = pregme::evaluate_direct_control(config, s);
    if (!r) {throw std::runtime_error("candidate rejected");}
    const double error = actual.angularDistance(ref.q);
    if (std::abs(Eigen::Map<const Vec>(r->quaternion_vector.data()).norm() -
      std::sin(.5 * error)) > 1.e-10)
    {
      throw std::runtime_error("quaternion error inconsistency");
    }
    std::cout << stamp << ',' << t << ',' << (ta - ref.stamp) / 1000. << ',' <<
      error * 180. / std::acos(-1.) << ',' << pm << ',' << am;
    for (double x : r->force_frd_n) {std::cout << ',' << x;}
    for (double x : r->torque_frd_nm) {std::cout << ',' << x;}
    for (double x : r->normalized_unclipped) {std::cout << ',' << x;}
    std::cout << '\n';
  }
  return p0 ? 0 : 2;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
