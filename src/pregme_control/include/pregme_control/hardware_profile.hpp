#pragma once

#include <string>
#include "pregme_control/shadow_observer.hpp"

namespace rclcpp {class Node;}

namespace pregme_control
{
struct HardwareProfile {
  ShadowConfig shadow{};
  double diagonal_m{};
  pregme::Vector3d cg_frd_m{};
  std::string identity, version, source, accuracy, digest;
  bool calibrated{};
};

HardwareProfile read_hardware_profile(rclcpp::Node & node, bool synthetic_only);
int run_hardware_shadow(int argc, char ** argv, bool synthetic_only);
}  // namespace pregme_control
