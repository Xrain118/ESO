// Host test only. Keep the D0 replay log format, flush after node shutdown.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <unistd.h>
#include <rmw/rmw.h>
#include <eso_interfaces/msg/pregme_status.hpp>

namespace
{
struct Entry {
  char kind[16], topic[256], node[128], legacy[512];
  rmw_gid_t gid;
  int rc;
  int64_t time;
};
Entry entries[16384];
std::atomic<unsigned> count{};
int64_t now()
{
  using namespace std::chrono;
  return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
}
int64_t started;
__attribute__((constructor)) void start() {started = now();}
Entry & record(const char * kind, const rmw_publisher_t * p, const rmw_node_t * node = nullptr)
{
  const auto i = count.fetch_add(1);
  static thread_local Entry overflow;
  auto & r = i < std::size(entries) ? entries[i] : overflow;
  r.time = now();
  snprintf(r.kind, sizeof(r.kind), "%s", kind);
  snprintf(r.topic, sizeof(r.topic), "%s", p ? p->topic_name : "null");
  if (node) {
    snprintf(r.node, sizeof(r.node), "%s%s", node->namespace_, node->name);
  }
  if (p && rmw_get_gid_for_publisher(p, &r.gid) != RMW_RET_OK) {r.gid = {};}
  return r;
}
__attribute__((destructor)) void finish()
{
  const char * path = std::getenv("D41_LIFE");
  if (!path) {return;}
  auto fp = fopen(path, "wx");
  if (!fp) {return;}
  auto log = fopen(std::getenv("D0_AUDIT"), "wx");
  if (!log) {fclose(fp); return;}
  fprintf(fp, "start,%d,%ld\n", getpid(), started);
  for (unsigned i = 0; i < count && i < std::size(entries); ++i) {
    auto & r = entries[i];
    fprintf(fp, "%u,%ld,%s,%s,%s,%d,", i+1, r.time, r.kind, r.node, r.topic, r.rc);
    for (auto x : r.gid.data) {fprintf(fp, "%02x", x);}
    fputc('\n', fp);
    if (*r.legacy) {fprintf(log, "%s\n", r.legacy);}
  }
  fprintf(fp, "end,%u,%ld\n", count.load(), now());
  fclose(log);
  fclose(fp);
}
}
#define NEXT(fn) reinterpret_cast<decltype(&fn)>(dlsym(RTLD_NEXT, #fn))

extern "C" rmw_publisher_t * rmw_create_publisher(
  const rmw_node_t * n, const rosidl_message_type_support_t * type, const char * topic,
  const rmw_qos_profile_t * qos, const rmw_publisher_options_t * options)
{
  auto p = NEXT(rmw_create_publisher)(n, type, topic, qos, options);
  auto & r = record("create", p, n);
  r.rc = p ? 0 : -1;
  snprintf(r.legacy, sizeof(r.legacy), "create %s", topic);
  return p;
}
extern "C" rmw_ret_t rmw_destroy_publisher(rmw_node_t * n, rmw_publisher_t * p)
{
  auto & r = record("destroy", p, n);
  return r.rc = NEXT(rmw_destroy_publisher)(n, p);
}
extern "C" rmw_ret_t rmw_publish(
  const rmw_publisher_t * p, const void * data, rmw_publisher_allocation_t * a)
{
  auto & r = record("publish", p);
  if (!strcmp(r.topic, "/eso/pregme/status")) {
    const auto & m = *static_cast<const eso_interfaces::msg::PregmeStatus *>(data);
    const auto & f = m.thrust_setpoint_frd;
    const auto & t = m.torque_setpoint_frd;
    snprintf(r.legacy, sizeof(r.legacy),
      "publish %s %lu %u %u %d %d %g %g %g %g %g %g %d %u %u %lu %lu %lu %lu %lu",
      r.topic, m.timestamp, m.active_mode, m.requested_mode, m.output_enabled, m.offboard_preparing,
      f[0], f[1], f[2], t[0], t[1], t[2], m.input_valid, m.eso_update_count, m.fault_flags,
      m.position_eso_timestamp_sample, m.position_eso_thrust_timestamp_sample,
      m.position_eso_attitude_timestamp_sample, m.attitude_eso_timestamp_sample,
      m.attitude_eso_torque_timestamp_sample);
  }
  return r.rc = NEXT(rmw_publish)(p, data, a);
}
extern "C" rmw_ret_t rmw_publish_serialized_message(
  const rmw_publisher_t * p, const rmw_serialized_message_t * data, rmw_publisher_allocation_t * a)
{
  return record("serialized", p).rc = NEXT(rmw_publish_serialized_message)(p, data, a);
}
extern "C" rmw_ret_t rmw_publish_loaned_message(
  const rmw_publisher_t * p, void * data, rmw_publisher_allocation_t * a)
{
  return record("loaned", p).rc = NEXT(rmw_publish_loaned_message)(p, data, a);
}
