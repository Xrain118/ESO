#include "pregme_control/hardware_profile.hpp"

#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <nlohmann/json.hpp>
#include <openssl/sha.h>
#include <rclcpp/rclcpp.hpp>

namespace pregme_control
{
namespace
{
void require(bool condition, const std::string & why)
{
  if (!condition) {throw std::invalid_argument(why);}
}

std::string exact(double value)
{
  require(std::isfinite(value), "nonfinite calibration");
  std::uint64_t bits;
  static_assert(sizeof(bits) == sizeof(value) && std::numeric_limits<double>::is_iec559);
  std::memcpy(&bits, &value, sizeof(bits));
  std::ostringstream out;
  out << std::hex << std::setfill('0') << std::setw(16) << bits;
  return out.str();
}

std::string digest(const nlohmann::json & values)
{
  const auto bytes = values.dump();
  unsigned char hash[SHA256_DIGEST_LENGTH];
  SHA256(reinterpret_cast<const unsigned char *>(bytes.data()), bytes.size(), hash);
  std::ostringstream out;
  for (unsigned char x : hash) {
    out << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned>(x);
  }
  return out.str();
}
}  // namespace

HardwareProfile read_hardware_profile(rclcpp::Node & node, bool synthetic_only)
{
  HardwareProfile p;
  nlohmann::json values;
  const auto & overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  bool complete = true, defaults_only = true;
  // One typed read feeds both the hash and the observer. Include ROS overrides.
  auto read = [&](std::string key, auto fallback) {
      const auto name = "hardware." + key;
      complete &= overrides.count(name) != 0;
      const auto value = node.declare_parameter(name, fallback);
      defaults_only &= value == fallback;
      using T = decltype(fallback);
      if constexpr (std::is_same_v<T, double>) {
        values[key] = exact(value);
      } else if constexpr (std::is_same_v<T, std::vector<double>>) {
        require(value.size() == fallback.size(), name + " wrong length");
        for (double x : value) {values[key].push_back(exact(x));}
      } else {
        values[key] = value;
      }
      return value;
    };
  auto array = [&](std::string key, auto & target) {
      auto v = read(key, std::vector<double>(target.size()));
      std::copy(v.begin(), v.end(), target.begin());
    };
  require(read("schema", int64_t{1}) == 1, "unsupported hardware schema");
  p.identity = read("identity", std::string("unverified"));
  p.version = read("version", std::string("unset"));
  p.source = read("source", std::string("unset"));
  p.accuracy = read("accuracy", std::string("unset"));
  p.digest = node.declare_parameter<std::string>("hardware.parameter_set_sha256", "unset");
  auto & cfg = p.shadow;
  auto & c = cfg.calibration;
  c.mass_kg = read("mass_kg", 0.0);
  p.diagonal_m = read("diagonal_m", 0.0);
  array("cg_frd_m", p.cg_frd_m);
  array("inertia_cg_frd_kg_m2", c.inertia_frd_kg_m2);
  c.thrust_n_per_unit = read("thrust_n_per_unit", 0.0);
  array("torque_nm_per_unit", c.torque_nm_per_unit);
  array("position_alpha", cfg.position.alpha);
  array("position_epsilon", cfg.position.epsilon);
  array("attitude_alpha", cfg.attitude.alpha);
  array("attitude_epsilon", cfg.attitude.epsilon);
  cfg.position.w = cfg.attitude.w = read("w", 0.0);
  cfg.position.d = cfg.attitude.d = read("d", 0.0);
  const auto match = read("match_tolerance_us", int64_t{60000});
  const auto timeout = read("input_timeout_us", int64_t{150000});
  const auto lo = read("min_dt_us", int64_t{2000});
  const auto hi = read("max_dt_us", int64_t{50000});
  for (const auto & kv : overrides) {
    require(node.has_parameter(kv.first), "unsupported parameter " + kv.first);
  }
  if (!synthetic_only && p.identity == "unverified" && p.digest == "unset") {
    require(defaults_only, "partial unverified profile");
    return p;  // Mode 0 only. No observer can be constructed.
  }
  require(complete && p.identity == (synthetic_only ? "synthetic_test_only" : "measured_frd"),
    "incomplete or incompatible calibration identity");
  for (const auto & text : {p.version, p.source, p.accuracy}) {
    require(text != "unset" && text.find_first_not_of(" \t\r\n") != std::string::npos,
      "missing calibration provenance");
  }
  if (!synthetic_only) {
    require(p.source.rfind("measurement:", 0) == 0 && p.source.size() > 12,
      "expected measurement: provenance");
  }
  require(digest(values) == p.digest, "hardware SHA-256 mismatch");
  require(match > 0 && match <= timeout && timeout <= 200000 && lo > 0 && lo < hi &&
    hi <= timeout, "invalid hardware timing");
  cfg.match_tolerance_us = match;
  cfg.input_timeout_ns = timeout * 1000;
  cfg.position.minimum_period_s = cfg.attitude.minimum_period_s = lo / 1000000.0;
  cfg.position.maximum_period_s = cfg.attitude.maximum_period_s = hi / 1000000.0;
  require(p.diagonal_m > 0 && is_valid(cfg), "invalid calibration, gains or inertia");
  using Matrix = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>;
  const Eigen::Map<const Matrix> inertia(c.inertia_frd_kg_m2.data());
  Eigen::SelfAdjointEigenSolver<Matrix> solver(inertia, Eigen::EigenvaluesOnly);
  const auto & j = solver.eigenvalues();
  require(inertia == inertia.transpose() && solver.info() == Eigen::Success && j.allFinite() &&
    j[0] > 0 && j[2] <= j[0] + j[1], "unphysical principal moments");
  p.calibrated = true;
  return p;
}
}  // namespace pregme_control
