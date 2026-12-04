#pragma once

#include <algorithm>
#include <cmath>

#include "nmpc_driving/nmpc.hpp"
#include "vehicle_params.hpp"

namespace nmpc_driving::test {

// Same dynamic bicycle as the solver, integrated with fine RK4 and input
// saturation. ponytail: no plant/model mismatch yet; add actuator delay and
// parameter error here to test robustness.
inline State derivative(const State &s, const Input &u) {
  using namespace params;
  const double af = s[kDelta] - std::atan2(s[kVy] + kLf * s[kR], s[kVx]);
  const double ar = -std::atan2(s[kVy] - kLr * s[kR], s[kVx]);
  const double fyf = kCf * af, fyr = kCr * ar;
  return {
      s[kVx] * std::cos(s[kPsi]) - s[kVy] * std::sin(s[kPsi]),
      s[kVx] * std::sin(s[kPsi]) + s[kVy] * std::cos(s[kPsi]),
      s[kR],
      u.accel - fyf * std::sin(s[kDelta]) / kMass + s[kVy] * s[kR],
      (fyf * std::cos(s[kDelta]) + fyr) / kMass - s[kVx] * s[kR],
      (kLf * fyf * std::cos(s[kDelta]) - kLr * fyr) / kYawInertia,
      u.steer_rate,
  };
}

inline State step(State s, Input u, double dt, int substeps = 50) {
  using namespace params;
  u.accel = std::clamp(u.accel, kAccelMin, kAccelMax);
  u.steer_rate = std::clamp(u.steer_rate, -kSteerRateMax, kSteerRateMax);
  const double h = dt / substeps;
  auto add = [](State a, const State &b, double c) {
    for (size_t i = 0; i < a.size(); ++i)
      a[i] += c * b[i];
    return a;
  };
  for (int i = 0; i < substeps; ++i) {
    const State k1 = derivative(s, u);
    const State k2 = derivative(add(s, k1, h / 2), u);
    const State k3 = derivative(add(s, k2, h / 2), u);
    const State k4 = derivative(add(s, k3, h), u);
    for (size_t j = 0; j < s.size(); ++j)
      s[j] += h / 6 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
    s[kDelta] = std::clamp(s[kDelta], -kSteerMax, kSteerMax);
  }
  return s;
}

} // namespace nmpc_driving::test
