// Appended by build_c2k_replay.py. Host-only, no executor or real-time sleeps.
#include <rclcpp/serialization.hpp>
#include <fstream>
#include <iostream>
#include <cstring>
#include <unistd.h>

#ifndef PREGME_V118_READONLY
#error "Only v1.18 Mode 0 can be replayed"
#endif

namespace pregme_control
{
struct Replay
{
  PregmeControlNode node;
  using Tracker = pregme::TimestampTracker;
  Tracker * const trackers[8]{
    &node.local_timestamp_, &node.attitude_timestamp_, &node.angular_velocity_timestamp_,
    &node.vehicle_status_timestamp_, &node.allocator_timestamp_, &node.reference_timestamp_,
    &node.native_thrust_timestamp_, &node.native_torque_timestamp_};

  template<class M>
  static std::shared_ptr<M> read(const rclcpp::SerializedMessage & bytes)
  {
    auto message = std::make_shared<M>();
    rclcpp::Serialization<M> codec;
    codec.deserialize_message(&bytes, message.get());
    return message;
  }

  void dispatch(unsigned channel, const rclcpp::SerializedMessage & bytes)
  {
    using namespace px4_msgs::msg;
    switch (channel) {
      case 0: node.on_local_position(read<VehicleLocalPosition>(bytes)); break;
      case 1: node.on_attitude(read<VehicleAttitude>(bytes)); break;
      case 2: node.on_angular_velocity(read<VehicleAngularVelocity>(bytes)); break;
      case 3: node.on_vehicle_status(read<VehicleStatus>(bytes)); break;
      case 4: node.on_allocator_status(read<ControlAllocatorStatus>(bytes)); break;
      case 5: node.on_reference(read<VehicleLocalPositionSetpoint>(bytes)); break;
      case 6: node.on_native_thrust(read<VehicleThrustSetpoint>(bytes)); break;
      case 7: node.on_native_torque(read<VehicleTorqueSetpoint>(bytes)); break;
      case 8: node.on_timesync(*read<TimesyncStatus>(bytes)); break;
      // Actual C2-I status and events are observations, not C2-J inputs.
      case 9: case 10: case 17: case 18: break;
      case 16: node.tick(); break;
      default: throw std::runtime_error("invalid channel or control data");
    }
  }

  void replay(const char * src)
  {
    // Header layout is checked separately by the Python reader.
    struct Header {
      std::uint64_t order;
      std::int64_t monotonic, wall;
      char metadata[56];
      std::uint32_t channel, bytes;
    } h{};
    static_assert(sizeof(Header) == 88 && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);
    std::ifstream file(src, std::ios::binary);
    std::ofstream out("decisions.csv");
    out.exceptions(std::ofstream::failbit | std::ofstream::badbit);
    out << "order,channel,trusted,accepted,high_water,rejected,latched,reset,mask,fault,input_valid\n";
    std::uint64_t n{};
    bool ended = false;
    while (file.read(reinterpret_cast<char *>(&h), sizeof(h))) {
      const auto i = h.channel;
      if (ended || ++n != h.order || (n == 1) != (i == 17) || h.bytes > 65536 ||
        (i < 16 ? h.bytes < 4 : h.bytes != 0))
      {
        throw std::runtime_error("bad order/size");
      }
      ended = i == 18;
      rclcpp::SerializedMessage bytes(h.bytes);
      auto & data = bytes.get_rcl_serialized_message();
      if (h.bytes && !file.read(reinterpret_cast<char *>(data.buffer), h.bytes)) {
        throw std::runtime_error("short CDR");
      }
      data.buffer_length = h.bytes;
      k_mono = h.monotonic;
      k_wall = h.wall;
      const auto previous = i < 8 ? trackers[i]->high_water_us() : 0;
      dispatch(i, bytes);
      const auto high = i < 8 ? trackers[i]->high_water_us() : 0;
      const auto & m = node.status_message_;
      if (m.output_enabled || m.active_mode || m.requested_mode || m.offboard_preparing ||
        std::any_of(m.thrust_setpoint_frd.begin(), m.thrust_setpoint_frd.end(), [](float x) {return x != 0;}) ||
        std::any_of(m.torque_setpoint_frd.begin(), m.torque_setpoint_frd.end(), [](float x) {return x != 0;}))
      {
        throw std::runtime_error("unexpected output");
      }
      out << h.order << ',' << i << ',' << node.clock_ready_ << ',' << (high && high != previous)
          << ',' << high << ',' << (i < 8 && node.source_times_[i+1].rejected)
          << ',' << (i < 8 && trackers[i]->fault_latched()) << ',' << node.reset_count_ << ','
          << (i == 16 ? m.validity_flags : 0) << ',' << (i == 16 ? m.fault_flags : 0)
          << ',' << (i == 16 && m.input_valid) << '\n';
    }
    if (!ended || !file.eof() || file.gcount()) {throw std::runtime_error("incomplete file");}
    out.close();
  }
};
}  // namespace pregme_control

int main(int argc, char ** argv)
{
  auto env = [](const char * key) {return std::string(std::getenv(key) ? std::getenv(key) : "");};
  if (argc != 3 || geteuid() != 0 || env("ROS_DOMAIN_ID") != "93" ||
    env("ROS_LOCALHOST_ONLY") != "1" || env("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp" ||
    env("PARENT_IPC").empty() || env("PARENT_NET").empty()) {return 2;}
  const char * args[]{"k2", "--ros-args", "--params-file", argv[2]};
  rclcpp::init(4, args);
  pregme_control::Replay{}.replay(argv[1]);
  rclcpp::shutdown();
  return 0;
}
