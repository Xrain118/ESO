#include "pregme_control/shadow_profile.hpp"

#include <fstream>
#include <iomanip>
#include <iterator>
#include <sstream>
#include <stdexcept>

#include <openssl/sha.h>
#include <yaml-cpp/yaml.h>

namespace pregme_control
{
namespace
{

std::string contents(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  if (!file) {throw std::invalid_argument("cannot read shadow parameters: " + path);}
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::string sha256(const std::string & data)
{
  unsigned char digest[SHA256_DIGEST_LENGTH];
  if (!SHA256(reinterpret_cast<const unsigned char *>(data.data()), data.size(), digest)) {
    throw std::runtime_error("cannot hash shadow parameters");
  }
  std::ostringstream result;
  for (const auto byte : digest) {
    result << std::hex << std::setfill('0') << std::setw(2) << static_cast<unsigned>(byte);
  }
  return result.str();
}

}  // namespace

ShadowConfig load_shadow_profile(
  const std::string & directory, const std::string & profile, const std::string & expected_sha256)
{
  if (profile != "dragonfly_sitl_frd_v1" && profile != "dragonfly_roll300_frd_v1") {
    throw std::invalid_argument("unknown shadow profile");
  }
  const auto model_text = contents(directory + "/" + profile + ".yaml");
  const auto paper_text = contents(directory + "/paper_default.yaml");
  if (sha256(model_text + paper_text) != expected_sha256) {
    throw std::invalid_argument("shadow model or paper parameters changed");
  }
  const auto model = YAML::Load(model_text);
  const auto paper = YAML::Load(paper_text);
  const auto match_ms = model["match_tolerance_ms"].as<int>();
  const auto timeout_ms = model["input_timeout_ms"].as<int>();
  if (model["profile"].as<std::string>() != profile ||
    !paper["paper"]["formulas_frozen"].as<bool>() ||
    match_ms <= 0 || match_ms > timeout_ms || timeout_ms < 20 || timeout_ms > 1000)
  {
    throw std::invalid_argument("invalid simulation profile or sampling window");
  }
  const auto df = [&model](const char * key) {return model[key].as<double>();};
  // D=diag(1,-1,-1)，I_FRD=D I_FLU D。只改变 xy 和 xz 的符号。
  const auto xy = -df("DF_IXY"), xz = -df("DF_IXZ"), yz = df("DF_IYZ");
  const auto eso = [&](const char * channel) {
      const auto values = paper[channel]["eso"];
      return pregme::EsoConfig{
        values["alpha_s_inv"].as<pregme::Vector3d>(), values["epsilon"].as<pregme::Vector3d>(),
        paper["variable_gain"]["w"].as<double>(), paper["variable_gain"]["d"].as<double>(),
        df("minimum_period_s"), df("maximum_period_s")};
    };
  ShadowConfig config{
    {df("DF_MASS"), {df("DF_IXX"), xy, xz, xy, df("DF_IYY"), yz, xz, yz, df("DF_IZZ")},
      df("DF_ACC"), df("DF_RATE")},
    eso("position"), eso("attitude"), static_cast<std::uint64_t>(match_ms) * 1000,
    timeout_ms * 1000000LL};
  if (!is_valid(config)) {throw std::invalid_argument("invalid shadow calibration or ESO gains");}
  if (profile == "tri_vector_ned_v1") {
    // 不允许同时替换文件和 ROS 摘要来改变 M1 冻结值。
    if (expected_sha256 != "1631a7e3e4c0f310f57d6f081d108aa4b1414e0eb138ddfc6652281aeea4a1f0") {
      throw std::invalid_argument("Tri requires the frozen M1 parameter set");
    }
    const auto p = paper["position"];
    const auto envelope = p["performance_envelope"];
    const auto l = envelope["l_s_inv"].as<double>();
    const auto mass = paper["nominal_platform"];
    config.tri_position = pregme::TriPositionConfig{
      config.position,
      {envelope["rho_0_m"].as<pregme::Vector3d>(), envelope["rho_inf_m"].as<pregme::Vector3d>(),
        {l, l, l}},
      p["preset_error_trajectory"]["c"].as<pregme::Vector3d>(),
      {p["control"]["lambda_diagonal"].as<pregme::Vector3d>(),
        p["control"]["k_diagonal"].as<pregme::Vector3d>()},
      mass["quadcopter_mass_kg"].as<double>() + mass["robotic_arm_mass_kg"].as<double>()};
  }
  return config;
}

}  // namespace pregme_control
