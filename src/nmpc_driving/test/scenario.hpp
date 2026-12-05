#pragma once

// Closed-loop scenario shared by the gtest and the solve-time benchmark:
// lane keeping on y = 0 at 10 m/s with a static obstacle in the lane.

#include <vector>

#include "nmpc_driving/nmpc.hpp"
#include "vehicle_params.hpp"

namespace nmpc_driving::test {

constexpr double kVref = 10.0;     // m/s
constexpr double kSimTime = 8.0;   // s
constexpr double kHalfWidth = 0.98; // m, Audibot body half-width (#19)
const Obstacle kObstacle{40.0, 0.0,
                         1.0 + kHalfWidth + 0.3}; // 1 m obstacle, 0.3 m buffer
const State kStart{0.0, 0.5, 0.0, kVref,
                   0.0, 0.0, 0.0}; // 0.5 m off the lane centre

// Straight lane y = 0 sampled ahead of the vehicle at the target speed.
inline std::vector<RefPoint> lane_reference(const State &s) {
  std::vector<RefPoint> ref(Nmpc::horizon() + 1);
  for (int k = 0; k <= Nmpc::horizon(); ++k)
    ref[k] = {s[kX] + kVref * params::kDt * k, 0.0, 0.0, kVref};
  return ref;
}

} // namespace nmpc_driving::test
