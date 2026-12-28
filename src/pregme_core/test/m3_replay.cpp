// 只链接核心。测试进程从标准输入读取已校验的 M2 输入，完全不读取期望输出。
#include <cfenv>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>

#include "pregme_core/tri_math.hpp"
#include "pregme_core/types.hpp"

namespace
{
using namespace pregme;
static_assert(!algorithm_ready(), "M3 只允许离线验算");
constexpr Matrix3dRowMajor identity{1, 0, 0, 0, 1, 0, 0, 0, 1};

template<std::size_t N = 3>
std::array<double, N> read()
{
  std::array<double, N> result{};
  for (auto & v : result) {
    std::string token;
    std::cin >> token;
    v = std::stod(token);
  }
  return result;
}

template<class T>
void emit(const T & values)
{
  for (auto value : values) {std::cout << ' ' << value;}
}

struct Channel {
  EsoConfig eso;
  EnvelopeParameters limits;
  Vector3d c;
  TrackingGains gains;
};

Channel channel()
{
  Channel ch{};
  ch.eso.alpha = read();
  ch.eso.epsilon = read();
  std::cin >> ch.eso.w >> ch.eso.d >> ch.eso.minimum_period_s >> ch.eso.maximum_period_s;
  ch.limits = {read(), read(), read()};
  ch.c = read();
  ch.gains = {read(), read()};
  return ch;
}

void emit_eso(const EsoUpdate & u)
{
  std::cout << ' ' << to_string(u.status) << ' ' << u.valid << ' ' << u.integrated;
  emit(u.estimate.h);
  emit(u.estimate.innovation);
  emit(u.estimate.disturbance_hat);
}

void emit_performance(const PerformanceSample & p)
{
  emit(p.rho);
  emit(p.preset.beta);
  emit(p.preset.beta_dot);
  emit(p.preset.beta_ddot);
}

void emit_position(const PositionTracking & p)
{
  emit(p.z);
  emit(p.z_dot);
  emit(p.sliding);
  emit(p.t_ned_n);
  emit(p.known_ned_m_s2);
}

void emit_projection(const TriProjection & p)
{
  emit(p.thrust_ned);
  emit(p.torque_frd);
  emit(p.force_frd_n);
  emit(p.outside_unit_range);
  std::cout << ' ' << p.positive_down;
}

void read_position(DirectControlSample & x, Vector3d & velocity)
{
  const auto p = read();
  velocity = read();
  const auto pd = read();
  const auto vd = read();
  x.desired_acceleration_ned_m_s2 = read();
  for (std::size_t i = 0; i < 3; ++i) {
    x.position_error_ned_m[i] = p[i] - pd[i];
    x.velocity_error_ned_m_s[i] = velocity[i] - vd[i];
  }
}

void segment(TriPositionSegments & segments, std::uint64_t stamp)
{
  TriPositionSample x{};
  x.timestamp_sample_us = stamp;
  auto & r = x.reference;
  std::cin >> r.timestamp_us;
  r.position_ned_m = read();
  r.velocity_ned_m_s = read();
  r.acceleration_ned_m_s2 = read();
  std::cin >> r.yaw_ned_rad >> r.yawspeed_ned_rad_s;
  x.position_ned_m = read();
  x.velocity_ned_m_s = read();
  x.thrust_ned = read();
  x.torque_frd = read();
  const auto result = segments.update(x);
  const char * names[] = {
    "initialized", "integrated", "duplicate", "HorizontalPositionUnset", "Invalid",
    "invalid_timestamp", "timestamp_regression", "invalid_input", "invalid_configuration",
    "dt_out_of_range", "outside_envelope"};
  std::cout << ' ' << names[static_cast<unsigned>(result.status)] << ' ' << bool(result.values);
  if (!result.values) {return;}
  const auto & v = *result.values;
  std::cout << ' ' << v.elapsed_s;
  emit(v.known.acceleration_ned_m_s2);
  emit(v.known.torque_frd_nm);
  emit(v.estimate.h);
  emit(v.estimate.innovation);
  emit(v.estimate.disturbance_hat);
  emit_performance(v.performance);
  emit(v.error_m);
  emit(v.tracking.z);
  emit(v.tracking.z_dot);
  emit(v.tracking.sliding);
  emit(v.tracking.t_ned_n);
}

void quantize(Vector3d & v)
{
  static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
  // 强制经过单精度存储。GCC 11 的 -O3 会消掉部分轴上连续的窄化与提升。
  for (auto & x : v) {
    const volatile float stored = static_cast<float>(x);
    x = stored;
  }
  emit(v);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc != 2) {return 1;}
  const std::string task(argv[1]);
  std::ios::sync_with_stdio(false);
  std::cin.tie(nullptr);
  std::cout << std::setprecision(17);
  using namespace pregme;
  double mass{};
  std::cin >> mass;
  const auto inertia = read<9>();
  const auto p = channel();
  const auto q = channel();
  auto tri_eso = p.eso;
  std::cin >> tri_eso.minimum_period_s >> tri_eso.maximum_period_s;
  TriPositionSegments segments({tri_eso, p.limits, p.c, p.gains, mass});
  VariableGainEso vp(p.eso), wq(q.eso);
  VariableGainEso sensor(task == "attitude_eso" ? q.eso : p.eso);
  Vector3d simulated_omega{}, previous_v{}, previous_w{}, e0{}, de0{}, q0{}, dq0{};
  std::uint64_t start{}, stamp{};
  while (std::cin >> stamp) {
    std::feclearexcept(FE_ALL_EXCEPT);
    std::cout << stamp;
    DirectControlSample x{};
    Vector3d velocity{};
    if (task == "position_eso" || task == "attitude_eso") {
      const bool angular = task == "attitude_eso";
      auto y = read();
      auto u = read();
      auto & observer = angular ? wq : vp;
      // 单精度只用于独立的传感器接口量化试验。
      emit_eso(observer.update(y, u, stamp));
      quantize(y);
      quantize(u);
      emit_eso(sensor.update(y, u, stamp));
    } else if (task == "rigid") {
      // 只复现 M2 合成夹具的前向欧拉步，不向观测器提供真实扰动。
      if (!start) {
        start = stamp;
        simulated_omega = read();
      }
      const auto u = rigid_body_acceleration(inertia, simulated_omega, read()).value();
      const auto injected = read();
      emit(u);
      for (std::size_t i = 0; i < 3; ++i) {
        simulated_omega[i] += 0.01 * (u[i] + injected[i]);
      }
    } else if (task == "segments") {
      segment(segments, stamp);
    } else if (task == "wrenches") {
      const auto rotation = read<9>();
      const auto t = read();
      const auto raw = project_tri(t, read(), rotation).value();
      emit_projection(raw);
      const auto known = tri_native_inputs(raw.thrust_ned, raw.torque_frd);
      std::cout << ' ' << bool(known);
      if (known) {
        emit(known->acceleration_ned_m_s2);
        emit(known->torque_frd_nm);
      }
    } else if (task == "position") {
      read_position(x, velocity);
      x.position_preset = {read(), read(), read()};
      x.disturbance_ned_m_s2 = read();
      emit(x.position_error_ned_m);
      emit_position(evaluate_position(mass, p.gains, x).value());
    } else if (task == "attitude") {
      x.rotation_ned_from_frd = read<9>();
      x.desired_rotation_ned_from_frd = read<9>();
      const auto body = read<9>();
      x.omega_frd_rad_s = read();
      x.desired_omega_rad_s = read();
      x.desired_omega_dot_rad_s2 = read();
      x.attitude_preset = {read(), read(), read()};
      x.disturbance_frd_rad_s2 = read();
      const auto a = evaluate_attitude(body, q.gains, x).value();
      emit(a.qv_dot);
      emit(a.torque_frd_nm);
    } else if (task == "loop") {
      read_position(x, velocity);
      x.rotation_ned_from_frd = read<9>();
      x.desired_rotation_ned_from_frd = identity;
      x.omega_frd_rad_s = read();
      if (!start) {
        start = stamp;
        e0 = x.position_error_ned_m;
        de0 = x.velocity_error_ned_m_s;
        const auto a = evaluate_attitude(inertia, q.gains, x).value();
        q0 = a.qv;
        dq0 = a.qv_dot;
      }
      // 已知输入来自上一拍 C++ 物理控制量，绝不使用 CSV 中的估计或控制量。
      const auto v = vp.update(velocity, previous_v, stamp, true);
      const auto w = wq.update(x.omega_frd_rad_s, previous_w, stamp, true);
      const double elapsed = static_cast<double>(stamp - start) / 1e6;
      const auto pp = evaluate_performance(p.limits, p.c, e0, de0, elapsed).value();
      const auto pq = evaluate_performance(q.limits, q.c, q0, dq0, elapsed).value();
      x.position_preset = pp.preset;
      x.attitude_preset = pq.preset;
      x.disturbance_ned_m_s2 = v.estimate.disturbance_hat;
      x.disturbance_frd_rad_s2 = w.estimate.disturbance_hat;
      const auto a = evaluate_position(mass, p.gains, x).value();
      const auto b = evaluate_attitude(inertia, q.gains, x).value();
      previous_v = a.known_ned_m_s2;
      previous_w = b.known_frd_rad_s2;
      std::cout << ' ' << elapsed;
      emit_eso(v);
      emit_performance(pp);
      emit(x.position_error_ned_m);
      emit_position(a);
      emit_eso(w);
      emit_performance(pq);
      std::cout << ' ' << b.q0;
      emit(b.qv);
      emit(b.z);
      emit(b.z_dot);
      emit(b.sliding);
      emit(b.nonlinear_f);
      emit(b.torque_frd_nm);
      emit(b.known_frd_rad_s2);
      emit_projection(project_tri(a.t_ned_n, b.torque_frd_nm, x.rotation_ned_from_frd).value());
    } else {return 2;}
    if (!std::cin || std::fetestexcept(FE_INVALID | FE_DIVBYZERO | FE_OVERFLOW)) {
      std::cerr << "输入或浮点异常 " << task << " " << stamp << '\n';
      return 3;
    }
    std::cout << '\n';
  }
  return std::cin.eof() ? 0 : 4;
}
