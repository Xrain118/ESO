// Private network namespace only. No spin, topic, service or control node.
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include "pregme_control/hardware_profile.hpp"

int main(int argc, char **argv) {
  using json = nlohmann::json;
  try {
    if (argc != 5 || !std::getenv("PARENT_NET")) return 2;
    const bool synthetic = std::string(argv[1]) == "synthetic_test_only";
    rclcpp::init(argc, argv);
    rclcpp::Node node("pregme_control", rclcpp::NodeOptions().enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false));
    if (node.declare_parameter<int64_t>("mode", 0) != 0 ||
        node.declare_parameter<bool>("enable_control_output", false) ||
        node.get_parameter("use_sim_time").as_bool()) return 3;
    auto p = pregme_control::read_hardware_profile(node, synthetic);
    auto &c = p.shadow.calibration;
    json result = {{"identity",p.identity},{"digest",p.digest},{"calibrated",p.calibrated},
      {"watermark",p.identity + ":" + p.version + ":" + p.digest.substr(0,12)},
      {"mass",c.mass_kg},{"cg",p.cg_frd_m},{"inertia",c.inertia_frd_kg_m2},
      {"thrust",c.thrust_n_per_unit},{"torque",c.torque_nm_per_unit}};
    if (p.calibrated) {
      result["position"] = pregme::position_known_input(c,{0.8f,0.2f,0.4f,-0.4f},{0,0,-0.42f}).value();
      result["attitude"] = pregme::attitude_known_input(c,{0.3f,-0.4f,0.5f},{0.02f,-0.03f,0.04f}).value();
    }
    std::ofstream("readback.json") << result.dump(2);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }
}
