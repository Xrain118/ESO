// Test-only lifecycle recorder. Delegate unchanged to the selected RMW.
#include <dlfcn.h>
#include <cstdlib>
#include <fstream>
#include <string>
#include <rmw/rmw.h>
#include <eso_interfaces/msg/pregme_status.hpp>

extern "C" rmw_publisher_t * rmw_create_publisher(
  const rmw_node_t * n, const rosidl_message_type_support_t * type,
  const char * topic, const rmw_qos_profile_t * qos, const rmw_publisher_options_t * options)
{
  auto original = reinterpret_cast<decltype(&rmw_create_publisher)>(
    dlsym(RTLD_NEXT, "rmw_create_publisher"));
  std::ofstream(std::getenv("D0_AUDIT"), std::ios::app) << "create " << topic << '\n';
  return original(n, type, topic, qos, options);
}

extern "C" rmw_ret_t rmw_publish(
  const rmw_publisher_t * p, const void * data, rmw_publisher_allocation_t * allocation)
{
  auto original = reinterpret_cast<decltype(&rmw_publish)>(dlsym(RTLD_NEXT, "rmw_publish"));
  std::ofstream log(std::getenv("D0_AUDIT"), std::ios::app);
  log << "publish " << p->topic_name;
  if (std::string(p->topic_name) == "/eso/pregme/status") {
    const auto & m = *static_cast<const eso_interfaces::msg::PregmeStatus *>(data);
    log << ' ' << m.timestamp << ' ' << int(m.active_mode) << ' ' << int(m.requested_mode)
        << ' ' << m.output_enabled << ' ' << m.offboard_preparing;
    for (auto x : m.thrust_setpoint_frd) {log << ' ' << x;}
    for (auto x : m.torque_setpoint_frd) {log << ' ' << x;}
    log << ' ' << m.input_valid << ' ' << m.eso_update_count << ' ' << m.fault_flags
        << ' ' << m.position_eso_timestamp_sample << ' ' << m.position_eso_thrust_timestamp_sample
        << ' ' << m.position_eso_attitude_timestamp_sample << ' ' << m.attitude_eso_timestamp_sample
        << ' ' << m.attitude_eso_torque_timestamp_sample;
  }
  log << '\n';
  return original(p, data, allocation);
}
