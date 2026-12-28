// Appended to the existing host lab in a temporary build only.
// The clock and all transports are memory substitutes. No board or serial driver.
#include <iomanip>
static size_t bytes_into_vector(void * ptr, const uint8_t * b, size_t size, uint8_t *) {
  auto & v = *static_cast<std::vector<uint8_t> *>(ptr);
  v.insert(v.end(), b, b+size);
  return size;
}
static void frame(uint8_t address, const uint8_t * bytes, size_t size) {
  uxrFramingIO io{};
  uxr_init_framing_io(&io, address);
  std::vector<uint8_t> v;
  uint8_t error = 0;
  assert(uxr_write_framed_msg(&io, bytes_into_vector, &v, bytes, size,
                              uint8_t(1-address), &error)==size);
  for (auto b : v) std::cout << std::hex << std::setfill('0') << std::setw(2) << int(b);
  std::cout << std::dec;
}
int main() {
  std::vector<Exchange> points;
  Exchange x{};
  while (std::cin >> x.start >> x.finish >> x.tx >> x.observation >> x.estimate >> x.rtt) {
    assert(x.finish-x.start == x.rtt);
    points.push_back(x);
  }
  assert(points.size()==151);
  std::cout << "index,synthetic_query_hex,synthetic_reply_hex\n";
  for (size_t i=0; i<points.size(); ++i) {
    auto p = points.at(i);
    Lab l;
    l.seed(p);
    now_us=p.start;
    l.due.push_back(p);
    l.overshoot=500;
    assert(uxr_sync_session(&l.session, 10));
    l.verify(p);
    assert(l.origins.size()==1 && l.request.size()==16);
    std::cout << i << ',';
    frame(1, l.request.data(), l.request.size());
    std::cout << ',';
    frame(0, l.response.data(), l.response.size());
    std::cout << '\n';
  }
  // A1. A late #5 is picked up before requesting #6. This is a possible path.
  const auto & a=points[4];
  const auto & b=points[5];
  const auto & c=points[6];
  assert(a.rtt==10087 && b.start-a.finish==2609 && c.start-b.finish==1001408);
  Lab lab;
  lab.seed(points[3]);
  lab.due={a,b,c};
  now_us=a.start;
  I before=lab.filter.offset();
  assert(!uxr_sync_session(&lab.session,10));
  assert(now_us==a.start+10000 && Pub::count==0);
  std::cerr<<"timeout_call5_us "<<now_us<<'\n';
  now_us=a.finish;
  (void)uxr_run_session_timeout(&lab.session,0);
  lab.verify(a);
  assert(Pub::count==1 && lab.filter.offset()==before);
  std::cerr<<"poll_reply5_us "<<now_us<<" filter_step 0\n";
  for (auto p : {b,c}) {
    now_us=p.start;
    assert(uxr_sync_session(&lab.session,10));
    lab.verify(p);
    std::cerr<<"success_us "<<now_us<<" origin_us "<<p.start<<'\n';
  }
  assert(Pub::count==3 && lab.due.empty());
  std::cerr<<"independent_callback_and_frame_pairs "<<points.size()<<'\n';
}
