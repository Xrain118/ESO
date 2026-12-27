// Secondary recorder. No control publishers, serial access, parameters or service calls.
// A DDS graph snapshot alone cannot identify which endpoint delivered a sample.
#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/control_allocator_status.hpp>
#include <px4_msgs/msg/vehicle_local_position_setpoint.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#include <unistd.h>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using namespace px4_msgs::msg;
static_assert(VehicleStatus::MESSAGE_VERSION == 4 && VehicleLocalPosition::MESSAGE_VERSION == 1);
static_assert(RMW_GID_STORAGE_SIZE == 24);

struct Sample {
  std::int64_t take_ns, wall_ns, write_ns, received_ns;
  std::uint64_t stamp, sample, sequence;
  std::array<unsigned char, 24> gid;
  std::uint64_t channel;
};
static_assert(sizeof(Sample) == 88);  // Python: <4q3Q24sQ on the little-endian bench

class Recorder : public rclcpp::Node {
public:
  Recorder() : rclcpp::Node("c2i_writer_probe", rclcpp::NodeOptions()
      .enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false))
  {
    rows.reserve(64000);
    add<VehicleLocalPosition, true>(0, "vehicle_local_position_v1");
    add<VehicleAttitude, true>(1, "vehicle_attitude");
    add<VehicleAngularVelocity, true>(2, "vehicle_angular_velocity");
    add<VehicleStatus, false>(3, "vehicle_status_v4");
    add<ControlAllocatorStatus, false>(4, "control_allocator_status");
    add<VehicleLocalPositionSetpoint, false>(5, "vehicle_local_position_setpoint");
    add<VehicleThrustSetpoint, true>(6, "vehicle_thrust_setpoint");
    add<VehicleTorqueSetpoint, true>(7, "vehicle_torque_setpoint");
  }
  std::vector<Sample> rows;
private:
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  template<class Msg, bool sampled> void add(std::uint64_t channel, const char * topic)
  {
    auto cb = [this, channel](const Msg & m, const rclcpp::MessageInfo & info) {
        const auto & r = info.get_rmw_message_info();
        Sample s{};
        s.take_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          Clock::now().time_since_epoch()).count();
        s.wall_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        s.write_ns = r.source_timestamp;
        s.received_ns = r.received_timestamp;
        s.stamp = m.timestamp;
        if constexpr (sampled) {s.sample = m.timestamp_sample;} else {s.sample = m.timestamp;}
        s.sequence = r.publication_sequence_number;
        std::copy_n(r.publisher_gid.data, s.gid.size(), s.gid.begin());
        s.channel = channel;
        rows.push_back(s);
      };
    subs.push_back(create_subscription<Msg>(std::string("/fmu/out/") + topic,
      rclcpp::SensorDataQoS(), cb));
  }
};

int main(int argc, char ** argv)
{
  if (argc != 2 || !std::getenv("ROS_LOCALHOST_ONLY") ||
    std::string(std::getenv("ROS_LOCALHOST_ONLY")) != "1") {return 2;}
  const std::string base(argv[1]);
  if (base.empty() || base.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789") !=
    std::string::npos || access((base+".gid").c_str(), F_OK) == 0) {return 3;}
  rclcpp::init(argc, argv);
  auto rec = std::make_shared<Recorder>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(rec);
  const auto deadline = Clock::now() + 100s;
  std::ofstream(base+".gidready") << getpid() << '\n';
  const auto stop = base+".stop";
  auto next = Clock::now();
  bool done = false;
  while (rclcpp::ok() && rec->rows.size() < 64000 && Clock::now() < deadline) {
    exec.spin_once(20ms);
    if (Clock::now() >= next) {
      if (access(stop.c_str(), F_OK) == 0) {done = true; break;}
      next = Clock::now() + 50ms;
    }
  }
  std::ofstream file(base+".gid", std::ios::binary);
  file.write(reinterpret_cast<const char *>(rec->rows.data()), rec->rows.size()*sizeof(Sample));
  file.close();
  exec.remove_node(rec);
  rclcpp::shutdown();
  if (!file || !done || rec->rows.empty()) {return 4;}
  std::ofstream(base+".giddone") << rec->rows.size() << '\n';
  return 0;
}
