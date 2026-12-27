#include "trace.hpp"
#include <algorithm>
#include <iostream>
#include <sys/resource.h>
#include <vector>

int main(int argc, char ** argv)
{
  using namespace std::chrono;
  if (argc != 3) {return 2;}
  const bool stall = std::string(argv[2]) == "stall";
  const int n = stall ? 10000 : 20000;
  std::vector<int64_t> elapsed(n);
  const auto start = steady_clock::now();
  {
    const std::string placeholder(64, '0');
    d41::Recorder sink(argv[1], placeholder, 0, placeholder.c_str(), stall);
    d41::Event event{};
    event.attempted = true;
    event.raw.size = 640;
    for (int i = 0; i < n; ++i) {
      if (!stall && i % 20 == 0) {
        std::this_thread::sleep_until(start + microseconds(250 * i));
      }
      event.seq = i + 1;
      const auto t = steady_clock::now();
      sink.push(event);
      elapsed[i] = duration_cast<nanoseconds>(steady_clock::now() - t).count();
    }
  }
  const double seconds = duration<double>(steady_clock::now() - start).count();
  rusage r{};
  getrusage(RUSAGE_SELF, &r);
  std::sort(elapsed.begin(), elapsed.end());
  std::cout << "seconds hz cpu_s rss_KiB p50_ns p99_ns max_ns\n" << seconds << ' ' <<
    n/seconds << ' ' << double(clock())/CLOCKS_PER_SEC << ' ' << r.ru_maxrss << ' ' <<
    elapsed[n/2] << ' ' << elapsed[n*99/100] << ' ' << elapsed.back() << '\n';
}
