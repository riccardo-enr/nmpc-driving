// Solve-time benchmark: runs the closed-loop lane scenario kRuns times and
// writes one CSV row per solve. Usage: solve_bench <out.csv> <git hash> [note]
// (note: free text, e.g. the Jetson power mode).

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <numeric>
#include <string>
#include <vector>

#include "nmpc_driving/nmpc.hpp"
#include "plant.hpp"
#include "scenario.hpp"

using namespace nmpc_driving;
using namespace nmpc_driving::test;

namespace {

constexpr int kRuns = 20;
constexpr int kQpIterCap = 50; // acados default qp_solver_iter_max (not set in generate_solver.py)

// Jetson: /proc/device-tree/model; x86: the CPU model name.
std::string hardware() {
  std::string line;
  if (std::ifstream dt("/proc/device-tree/model"); std::getline(dt, line))
    return line.c_str(); // drop the trailing NUL
  std::ifstream cpu("/proc/cpuinfo");
  while (std::getline(cpu, line))
    if (line.rfind("model name", 0) == 0)
      return line.substr(line.find(':') + 2);
  return "unknown";
}

double percentile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(q * (v.size() - 1))];
}

} // namespace

int main(int argc, char **argv) {
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <out.csv> <git hash> [note]\n", argv[0]);
    return 2;
  }
  std::ofstream csv(argv[1]);
  if (!csv) {
    std::fprintf(stderr, "cannot write %s\n", argv[1]);
    return 1;
  }
  const std::string hw = hardware();
  csv << "# git=" << argv[2] << "\n# hardware=" << hw
      << "\n# blasfeo=" << NMPC_BLASFEO_TARGET
      << "\n# horizon=" << Nmpc::horizon() << " dt=" << params::kDt
      << "\n# note=" << (argc > 3 ? argv[3] : "") << "\n"
      << "run,step,wall_ms,time_tot_ms,time_lin_ms,time_qp_ms,qp_iter,status\n";

  std::vector<double> wall;
  std::vector<int> iters;
  int failed = 0;
  const int steps = static_cast<int>(kSimTime / params::kDt);
  for (int run = 0; run < kRuns; ++run) {
    Nmpc mpc; // fresh solver: every run starts cold, like the gtest
    State s = kStart;
    for (int i = 0; i < steps; ++i) {
      const auto ref = lane_reference(s);
      const auto t0 = std::chrono::steady_clock::now();
      const Input u = mpc.solve(s, ref, {Nmpc::stationary(kObstacle)});
      const double ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
      const auto st = mpc.stats();
      csv << run << ',' << i << ',' << ms << ',' << st.time_tot_ms << ','
          << st.time_lin_ms << ',' << st.time_qp_ms << ',' << st.qp_iter << ','
          << mpc.status() << '\n';
      wall.push_back(ms);
      iters.push_back(st.qp_iter);
      failed += mpc.status() != 0;
      s = step(s, u, params::kDt);
    }
  }

  const double budget = 1e3 * params::kDt / 5;
  const double p99 = percentile(wall, 0.99);
  std::printf("%s | BLASFEO %s | N=%d | %d runs x %d solves\n", hw.c_str(),
              NMPC_BLASFEO_TARGET, Nmpc::horizon(), kRuns, steps);
  std::printf("solve wall time [ms]  p50 %.3f  p99 %.3f  max %.3f  (budget "
              "p99 <= %.1f)\n",
              percentile(wall, 0.5), p99,
              *std::max_element(wall.begin(), wall.end()), budget);
  std::printf("QP iterations         mean %.1f  max %d\n",
              static_cast<double>(std::accumulate(iters.begin(), iters.end(), 0)) /
                  iters.size(),
              *std::max_element(iters.begin(), iters.end()));
  std::printf("solves at QP cap %d   %ld of %zu (unconverged QP, see #6)\n",
              kQpIterCap,
              std::count_if(iters.begin(), iters.end(),
                            [](int n) { return n >= kQpIterCap; }),
              iters.size());
  std::printf("failed solves         %d\nwrote %s\n", failed, argv[1]);
  return p99 <= budget && failed == 0 ? 0 : 1;
}
