// Closed-loop regression: lane keeping at 10 m/s with a static obstacle in the
// lane. Checks tracking, comfort, safety-margin and solve-time KPIs against
// limits.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "nmpc_driving/nmpc.hpp"
#include "plant.hpp"
#include "scenario.hpp"

using namespace nmpc_driving;
using namespace nmpc_driving::test;

namespace {

double percentile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  return v[static_cast<size_t>(q * (v.size() - 1))];
}

} // namespace

TEST(ClosedLoop, AvoidsObstacleAndReturnsToLane) {
  Nmpc mpc;
  State s = kStart;
  const double obstacle_r = kObstacle.radius - kHalfWidth - 0.3;

  std::vector<double> solve_ms, lat_err_after, lat_acc, jerk;
  double min_clearance = 1e9, prev_acc = 0.0;
  int failed_solves = 0;
  const int steps = static_cast<int>(kSimTime / params::kDt);

  for (int i = 0; i < steps; ++i) {
    const auto t0 = std::chrono::steady_clock::now();
    const Input u =
        mpc.solve(s, lane_reference(s), {Nmpc::stationary(kObstacle)});
    solve_ms.push_back(std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t0)
                           .count());
    failed_solves += mpc.status() != 0;

    const State ds = test::derivative(s, u);
    const double ay =
        ds[kVy] + s[kVx] * s[kR]; // lateral acceleration, body frame
    lat_acc.push_back(std::abs(ay));
    if (i > 0)
      jerk.push_back(std::abs(ay - prev_acc) / params::kDt);
    prev_acc = ay;

    s = test::step(s, u, params::kDt);

    // clearance = gap between vehicle side and obstacle edge
    min_clearance = std::min(
        min_clearance, std::hypot(s[kX] - kObstacle.x, s[kY] - kObstacle.y) -
                           obstacle_r - kHalfWidth);
    if (s[kX] > kObstacle.x + 25.0)
      lat_err_after.push_back(std::abs(s[kY]));
  }

  double rms = 0.0;
  for (double e : lat_err_after)
    rms += e * e;
  rms = lat_err_after.empty() ? 1e9 : std::sqrt(rms / lat_err_after.size());

  std::printf("\n  KPI                          value     limit\n");
  std::printf("  min clearance [m]          %7.3f   >= 0.0\n", min_clearance);
  std::printf("  lateral RMS after [m]      %7.3f   <= 0.15\n", rms);
  std::printf("  max |lat accel| [m/s^2]    %7.3f   <= 6.0\n",
              *std::max_element(lat_acc.begin(), lat_acc.end()));
  std::printf("  p95 |lat jerk| [m/s^3]     %7.3f   (report)\n",
              percentile(jerk, 0.95));
  std::printf("  final speed [m/s]          %7.3f   10 +/- 0.5\n", s[kVx]);
  std::printf("  solve time p50/p99 [ms]    %7.3f / %.3f   p99 <= %.1f\n",
              percentile(solve_ms, 0.5), percentile(solve_ms, 0.99),
              1e3 * params::kDt / 5);
  std::printf("  failed solves              %7d   == 0\n\n", failed_solves);

  EXPECT_EQ(failed_solves, 0);
  EXPECT_GE(min_clearance, 0.0);
  EXPECT_LE(rms, 0.15);
  EXPECT_LE(*std::max_element(lat_acc.begin(), lat_acc.end()), 6.0);
  EXPECT_NEAR(s[kVx], kVref, 0.5);
  // real-time budget: one fifth of the control period
  EXPECT_LE(percentile(solve_ms, 0.99), 1e3 * params::kDt / 5);
}

// An obstacle walks across the lane at constant velocity; the solver gets its
// exact constant-velocity prediction. Checks safety only, not lane return.
TEST(ClosedLoop, AvoidsCrossingObstacle) {
  constexpr double kOx0 = 40.0, kOy0 = -4.0; // m, start below the lane
  constexpr double kOvy = 1.0;               // m/s, crossing speed (+y)
  const double radius = kObstacle.radius;    // same size and buffer as above
  const double obstacle_r = radius - kHalfWidth - 0.3;
  auto obstacle_at = [&](double t) {
    return Obstacle{kOx0, kOy0 + kOvy * t, radius};
  };

  Nmpc mpc;
  State s{0.0, 0.0, 0.0, kVref, 0.0, 0.0, 0.0};
  double min_clearance = 1e9;
  int failed_solves = 0;
  const int steps = static_cast<int>(kSimTime / params::kDt);

  for (int i = 0; i < steps; ++i) {
    const double t = i * params::kDt;
    ObstaclePrediction pred(Nmpc::horizon() + 1);
    for (int k = 0; k <= Nmpc::horizon(); ++k)
      pred[k] = obstacle_at(t + k * params::kDt);

    const Input u = mpc.solve(s, lane_reference(s), {pred});
    failed_solves += mpc.status() != 0;
    s = test::step(s, u, params::kDt);

    const Obstacle o = obstacle_at(t + params::kDt);
    min_clearance =
        std::min(min_clearance, std::hypot(s[kX] - o.x, s[kY] - o.y) -
                                    obstacle_r - kHalfWidth);
  }

  std::printf("\n  crossing: min clearance %.3f m (>= 0), failed solves %d\n\n",
              min_clearance, failed_solves);
  EXPECT_EQ(failed_solves, 0);
  EXPECT_GE(min_clearance, 0.0);
}

TEST(Nmpc, RejectsWrongReferenceLength) {
  Nmpc mpc;
  EXPECT_THROW(mpc.solve(State{0, 0, 0, 10, 0, 0, 0}, {}, {}),
               std::invalid_argument);
}

TEST(Nmpc, RejectsWrongPredictionLength) {
  Nmpc mpc;
  const State s{0, 0, 0, 10, 0, 0, 0};
  EXPECT_THROW(mpc.solve(s, lane_reference(s), {ObstaclePrediction(3)}),
               std::invalid_argument);
}

// #21: the reference resampled `age` s later starts at the car, not behind it.
TEST(ShiftReference, InterpolatesAndExtrapolates) {
  const double dt = 0.05;
  std::vector<RefPoint> ref;
  for (int k = 0; k < 5; ++k) // 10 m/s along x, yaw crossing +/-pi
    ref.push_back({10.0 * dt * k, 0.0, M_PI - 0.1 + 0.05 * k, 10.0 + k});
  EXPECT_EQ(shift_reference(ref, 0.0, dt).size(), ref.size());
  EXPECT_DOUBLE_EQ(shift_reference(ref, 0.0, dt)[2].x, ref[2].x);
  const auto s = shift_reference(ref, 0.02, dt); // 0.4 of a sample
  ASSERT_EQ(s.size(), ref.size());
  for (std::size_t k = 0; k < s.size(); ++k) {
    EXPECT_NEAR(s[k].x, 10.0 * (dt * k + 0.02), 1e-12); // last: extrapolated
    EXPECT_NEAR(s[k].v, 10.0 + k + 0.4, 1e-12);
    EXPECT_NEAR(s[k].psi, M_PI - 0.1 + 0.05 * (k + 0.4), 1e-12);
  }
  ref[3].psi -= 2.0 * M_PI; // wrapped yaw: interpolate the short way
  EXPECT_NEAR(std::remainder(shift_reference(ref, 0.02, dt)[2].psi -
                                 (M_PI - 0.1 + 0.05 * 2.4),
                             2.0 * M_PI),
              0.0, 1e-12);
}

// #24/#29: a first solve from 1.465 m/s, 0.5 m off the lane, never returned
// with ERK; with Radau IIA it converges. Below vx_min it is refused.
TEST(Nmpc, SolvesFromLowSpeed) {
  Nmpc mpc;
  const State slow{-16.90, 0.50, 0.0, 1.465, 0.0, 0.0, 0.0};
  const Input u = mpc.solve(slow, lane_reference(slow), {});
  EXPECT_EQ(mpc.status(), 0);
  EXPECT_TRUE(std::isfinite(u.accel) && std::isfinite(u.steer_rate));
  State below = slow;
  below[kVx] = 0.5 * params::kVxMin;
  EXPECT_THROW(mpc.solve(below, lane_reference(below), {}), std::invalid_argument);
  State nan_vx = kStart;
  nan_vx[kVx] = std::nan("");
  EXPECT_THROW(mpc.solve(nan_vx, lane_reference(kStart), {}), std::invalid_argument);
  EXPECT_NO_THROW(mpc.solve(kStart, lane_reference(kStart), {}));
}

// #23: obstacle predictions are shifted like the reference; radius unchanged.
TEST(ShiftPrediction, InterpolatesAndExtrapolates) {
  const double dt = 0.05;
  ObstaclePrediction pred;
  for (int k = 0; k < 5; ++k) // crossing at 1 m/s in y
    pred.push_back({40.0, -4.0 + dt * k, 2.0});
  EXPECT_DOUBLE_EQ(shift_prediction(pred, 0.0, dt)[2].y, pred[2].y);
  const auto s = shift_prediction(pred, 0.02, dt);
  ASSERT_EQ(s.size(), pred.size());
  for (std::size_t k = 0; k < s.size(); ++k) {
    EXPECT_NEAR(s[k].y, -4.0 + dt * k + 0.02, 1e-12); // last: extrapolated
    EXPECT_DOUBLE_EQ(s[k].x, 40.0);
    EXPECT_DOUBLE_EQ(s[k].radius, 2.0);
  }
}
