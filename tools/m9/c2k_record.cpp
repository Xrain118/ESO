// K1. Subscription-only. No serial port, parameters, service calls, or control publishers.
// CDR and RMW metadata come from the very same take, in executor order.
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <rclcpp/serialization.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <eso_interfaces/msg/pregme_status.hpp>
#include <eso_interfaces/msg/safety_event.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <sys/stat.h>
#include <unistd.h>

using namespace std::chrono_literals;
using namespace px4_msgs::msg;
using namespace eso_interfaces::msg;
using Clock = std::chrono::steady_clock;
using I64 = std::int64_t;
using U64 = std::uint64_t;
using Cdr = rclcpp::SerializedMessage;
using Info = rclcpp::MessageInfo;
static_assert(VehicleStatus::MESSAGE_VERSION == 4 && VehicleLocalPosition::MESSAGE_VERSION == 1);
static_assert(TimesyncStatus::SOURCE_PROTOCOL_DDS == 2 && RMW_GID_STORAGE_SIZE == 24);
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);

static I64 mono() {return std::chrono::duration_cast<std::chrono::nanoseconds>(
  Clock::now().time_since_epoch()).count();}
static I64 wall() {return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::system_clock::now().time_since_epoch()).count();}

static const std::pair<std::string, std::string> topics[]{
  {"/fmu/out/vehicle_local_position_v1", "px4_msgs/msg/VehicleLocalPosition"},
  {"/fmu/out/vehicle_attitude", "px4_msgs/msg/VehicleAttitude"},
  {"/fmu/out/vehicle_angular_velocity", "px4_msgs/msg/VehicleAngularVelocity"},
  {"/fmu/out/vehicle_status_v4", "px4_msgs/msg/VehicleStatus"},
  {"/fmu/out/control_allocator_status", "px4_msgs/msg/ControlAllocatorStatus"},
  {"/fmu/out/vehicle_local_position_setpoint", "px4_msgs/msg/VehicleLocalPositionSetpoint"},
  {"/fmu/out/vehicle_thrust_setpoint", "px4_msgs/msg/VehicleThrustSetpoint"},
  {"/fmu/out/vehicle_torque_setpoint", "px4_msgs/msg/VehicleTorqueSetpoint"},
  {"/fmu/out/timesync_status", "px4_msgs/msg/TimesyncStatus"},
  {"/eso/pregme/status", "eso_interfaces/msg/PregmeStatus"},
  {"/eso/pregme/safety_event", "eso_interfaces/msg/SafetyEvent"},
  {"/fmu/in/vehicle_command", "px4_msgs/msg/VehicleCommand"},
  {"/fmu/in/offboard_control_mode", "px4_msgs/msg/OffboardControlMode"},
  {"/fmu/in/vehicle_thrust_setpoint", "px4_msgs/msg/VehicleThrustSetpoint"},
  {"/fmu/in/vehicle_torque_setpoint", "px4_msgs/msg/VehicleTorqueSetpoint"},
  {"/fmu/in/pregme_correction", "eso_interfaces/msg/PregmeCorrection"}
};

// Humble's default GenericSubscription callback discards MessageInfo.
class RawSubscription final : public rclcpp::GenericSubscription
{
public:
  using GenericSubscription::GenericSubscription;
  std::function<void(const Cdr &, const Info &)> take;
  void handle_serialized_message(const std::shared_ptr<Cdr> & payload,
                                 const Info & info) override {take(*payload, info);}
};

// Python struct '<Q4q2Q24sII'. Channel 16 is a 50 Hz check, 17/18 start/end.
struct Header {
  U64 order;
  I64 mono_ns, wall_ns, source_ns, received_ns;
  U64 publication, reception;
  std::array<unsigned char, 24> gid;
  std::uint32_t channel, bytes;
};
static_assert(sizeof(Header) == 88 && std::size(topics) == 16);

template<class M> M decode(const Cdr & cdr)
{
  rclcpp::Serialization<M> codec;
  M value;
  codec.deserialize_message(&cdr, &value);
  return value;
}

static void require(bool ok, const char * message)
{
  if (!ok) {throw std::runtime_error(message);}
}

class Capture final : public rclcpp::Node
{
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  std::ofstream data_, graph_, details_, stats_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::array<U64, 19> count_{}, lost_{};
  std::array<I64, 19> latest_{};
  U64 sequence_{}, graph_count_{};
  I64 next_graph_{}, next_lease_{}, lease_seen_{}, last_lease_{};
  unsigned flags_{}, valid_{}, protocol_{};
  bool input_valid_{}, live_;
  std::string base_;

  void record(unsigned i, const Cdr * cdr = nullptr, const Info * info = nullptr)
  {
    Header h{};
    h.mono_ns = mono();
    h.wall_ns = wall();
    h.order = ++sequence_;
    h.channel = i;
    if (info) {
      const auto & r = info->get_rmw_message_info();
      h.source_ns = r.source_timestamp;
      h.received_ns = r.received_timestamp;
      h.publication = r.publication_sequence_number;
      h.reception = r.reception_sequence_number;
      std::copy_n(r.publisher_gid.data, h.gid.size(), h.gid.begin());
      require(cdr && cdr->size() >= 4 && cdr->size() <= 65536, "bad CDR length");
      h.bytes = cdr->size();
    }
    data_.write(reinterpret_cast<const char *>(&h), sizeof(h));
    if (cdr) {
      data_.write(reinterpret_cast<const char *>(cdr->get_rcl_serialized_message().buffer), h.bytes);
    }
    ++count_[i];
    latest_[i] = h.mono_ns;
    if (i == 3) {
      const auto m = decode<VehicleStatus>(*cdr);
      require(m.arming_state == VehicleStatus::ARMING_STATE_DISARMED && !m.hil_state &&
        !m.failsafe && m.nav_state != VehicleStatus::NAVIGATION_STATE_OFFBOARD, "vehicle unsafe");
    } else if (i == 8) {
      protocol_ = decode<TimesyncStatus>(*cdr).source_protocol;
    } else if (i == 9) {
      const auto m = decode<PregmeStatus>(*cdr);
      const auto zero = [](float x) {return x == 0;};
      require(!m.requested_mode && !m.active_mode && !m.output_enabled && !m.offboard_preparing &&
        !m.has_placeholder && !m.simulation_context_valid &&
        std::all_of(m.thrust_setpoint_frd.begin(), m.thrust_setpoint_frd.end(), zero) &&
        std::all_of(m.torque_setpoint_frd.begin(), m.torque_setpoint_frd.end(), zero), "ESO unsafe");
      flags_ = m.fault_flags;
      valid_ = m.validity_flags;
      input_valid_ = m.input_valid;
    } else if (i == 10) {
      const auto m = decode<SafetyEvent>(*cdr);
      require(!m.requested_mode && !m.active_mode, "unexpected mode in event");
    } else if (i >= 11 && i < 16) {
      throw std::runtime_error("control delivery");
    }
  }

  void subscribe(unsigned i)
  {
    const auto & [name, type] = topics[i];
    rclcpp::SubscriptionOptions opt;
    opt.event_callbacks.message_lost_callback = [this, i](rclcpp::QOSMessageLostInfo & e) {
        lost_[i] = e.total_count;
        throw std::runtime_error("RMW lost messages on " + topics[i].first);
      };
    auto s = std::make_shared<RawSubscription>(get_node_base_interface().get(),
      rclcpp::get_typesupport_library(type, "rosidl_typesupport_cpp"), name, type,
      rclcpp::SensorDataQoS(), [](std::shared_ptr<Cdr>) {
        throw std::runtime_error("missing MessageInfo");
      }, opt);
    s->take = [this, i](const Cdr & cdr, const Info & info) {record(i, &cdr, &info);};
    get_node_topics_interface()->add_subscription(s, opt.callback_group);
    subs_.push_back(s);
    stats_ << "topic " << i << ' ' << name << ' ' << type << '\n';
  }

  void endpoints(unsigned i, char kind, const std::vector<rclcpp::TopicEndpointInfo> & eps)
  {
    for (const auto & e : eps) {
      const auto & q = e.qos_profile().get_rmw_qos_profile();
      details_ << graph_count_ << ' ' << i << ' ' << kind << ' ' << e.node_name()
               << ' ' << e.topic_type() << ' ' << std::hex << std::setfill('0');
      for (auto b : e.endpoint_gid()) {details_ << std::setw(2) << static_cast<unsigned>(b);}
      details_ << std::dec << ' ' << q.reliability << ' ' << q.durability << ' ' << q.depth << '\n';
    }
  }

  void graph(I64 t)
  {
    ++graph_count_;
    const auto nodes = get_node_names();
    auto eso = std::count(nodes.begin(), nodes.end(), "/pregme_control");
    std::size_t writers = 0;
    for (const auto & entry : get_topic_names_and_types()) {
      if (entry.first.rfind("/fmu/in/", 0) == 0) {
        const auto n = count_publishers(entry.first);
        if (n) {stats_ << "writer " << t << ' ' << entry.first << ' ' << n << '\n';}
        writers += n;
      }
    }
    graph_ << graph_count_ << ' ' << t << ' ' << eso << ' ' << writers;
    std::array<std::size_t, 11> pubs{};
    for (unsigned i = 0; i < pubs.size(); ++i) {
      const auto & name = topics[i].first;
      const auto p = get_publishers_info_by_topic(name);
      pubs[i] = p.size();
      graph_ << ' ' << pubs[i];
      endpoints(i, 'P', p);
      endpoints(i, 'S', get_subscriptions_info_by_topic(name));
    }
    graph_ << ' ' << mono() << '\n';
    require(!writers && eso <= 1 && pubs[9] <= 1 && pubs[10] <= 1, "unsafe graph");
    if (t - latest_[17] >= 2000000000LL) {
      require(eso == 1 && pubs[9] == 1 && pubs[10] == 1, "missing ESO");
    }
    std::ofstream out(base_ + ".tmp");
    out << t << ' ' << sequence_ << ' ' << flags_ << ' ' << valid_ << ' ' << input_valid_
        << ' ' << protocol_ << ' ' << count_[8] << ' ' << count_[9] << ' ' << count_[3] << '\n';
    out.close();
    require(out && !std::rename((base_+".tmp").c_str(), (base_+".now").c_str()), "state file");
    data_.flush();
  }

public:
  Capture(std::string base, bool live) : Node("c2k_recorder", rclcpp::NodeOptions()
      .enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false)),
    live_(live), base_(std::move(base))
  {
    for (auto * f : {&data_, &graph_, &details_, &stats_}) {
      f->exceptions(std::ofstream::badbit | std::ofstream::failbit);
    }
    data_.open(base_+"/events.bin", std::ios::binary);
    graph_.open(base_+"/graph.txt");
    details_.open(base_+"/endpoints.txt");
    stats_.open(base_+"/meta.txt");
    stats_ << "format 1\nscope " << (live ? "board95" : "fixture93")
           << "\nqos SensorDataQoS best_effort volatile KeepLast 5\n";
    for (unsigned i = 0; i < std::size(topics); ++i) {subscribe(i);}
  }

  void run(rclcpp::Executor & exec, int duration)
  {
    std::string error;
    try {
      timer_ = create_wall_timer(20ms, [this]() {record(16);});
      record(17);
      const auto start = latest_[17];
      lease_seen_ = start;
      const auto end = start + duration * 1000000000LL;
      next_graph_ = start;
      while (rclcpp::ok() && mono() < end) {
        exec.spin_once(5ms);
        const auto t = mono();
        if (t >= next_lease_) {
          require(access((base_+".stop").c_str(), F_OK) != 0, "host stop");
          if (live_) {
            I64 value{};
            if (std::ifstream(base_+".lease") >> value && value > last_lease_) {
              last_lease_ = value;
              lease_seen_ = t;
            }
            require(t - lease_seen_ < 2500000000LL, "monitor lost");
          }
          if (t - start > 2000000000LL) {
            require(t - latest_[9] < 200000000LL && t - latest_[3] <= 750000000LL,
              "status timeout");
          }
          next_lease_ = t + 25000000;
        }
        if (t >= next_graph_) {
          graph(t);
          next_graph_ = t + 250000000;
        }
      }
      require(rclcpp::ok(), "shutdown");
      graph(mono());
    } catch (const std::exception & e) {error = e.what();}
    record(18);
    stats_ << "duration_s " << duration << "\nrows " << sequence_ << "\ngraphs " << graph_count_ << '\n';
    for (unsigned i = 0; i < count_.size(); ++i) {
      stats_ << "count " << i << ' ' << count_[i] << ' ' << lost_[i] << '\n';
    }
    stats_ << "result " << (error.empty() ? "complete" : error) << '\n';
    for (auto * f : {&data_, &graph_, &details_, &stats_}) {f->close();}
    require(error.empty(), error.c_str());
  }
};

int main(int argc, char ** argv)
{
  auto env = [](const char * key) {return std::string(std::getenv(key) ? std::getenv(key) : "");};
  try {
    require(argc == 3 && env("ROS_LOCALHOST_ONLY") == "1" &&
      env("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp", "bad arguments or DDS environment");
    const bool live = env("ROS_DOMAIN_ID") == "95";
    const std::string label = argv[1], seconds = argv[2];
    require(!label.empty() && label.find_first_not_of("abcdefghijklmnopqrstuvwxyz0123456789") ==
      std::string::npos, "bad label");
    require(live ? (seconds == "4" || seconds == "30" || seconds == "180") :
      (env("ROS_DOMAIN_ID") == "93" && seconds == "6"), "bad domain or window");
    require(mkdir(label.c_str(), 0700) == 0, "window must be new");
    rclcpp::init(0, nullptr);
    auto rec = std::make_shared<Capture>(label, live);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(rec);
    rec->run(exec, std::stoi(seconds));
    exec.remove_node(rec);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "Recorder stopped: " << e.what() << '\n';
    return 1;
  }
}
