#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

struct nmpc_solver_capsule;

namespace nmpc_driving {

// [X, Y, psi, vx, vy, r, delta]: world pose, body velocities, yaw rate,
// road-wheel angle
using State = std::array<double, 7>;
enum StateIdx { kX, kY, kPsi, kVx, kVy, kR, kDelta };

struct Input {
  double accel;      // m/s^2
  double steer_rate; // rad/s
};

// One reference sample per shooting node (e.g. the AI driver's planned
// trajectory).
struct RefPoint {
  double x, y, psi, v;
};

// Keep-out circle: radius already includes the vehicle half-width and margin.
struct Obstacle {
  double x, y, radius;
};

// Predicted keep-out circle at each shooting node: horizon() + 1 points, point
// k is the obstacle at time k * dt from now.
using ObstaclePrediction = std::vector<Obstacle>;

// Thin RAII wrapper around the acados-generated SQP-RTI solver.
class Nmpc {
public:
  Nmpc();
  ~Nmpc();
  Nmpc(const Nmpc &) = delete;
  Nmpc &operator=(const Nmpc &) = delete;

  // ERK nodes (5 RK4 steps of 10 ms) are stable only for vx >= this (#24);
  // below it the QP data turns non-finite and HPIPM never returns. Recompute
  // when dt, the step count or cf/cr change.
  static constexpr double kMinStableVx = 5.85; // m/s

  static int horizon();
  static int max_obstacles();

  // A static obstacle: the same circle at every node.
  static ObstaclePrediction stationary(const Obstacle &o) {
    return ObstaclePrediction(horizon() + 1, o);
  }

  // ref and every obstacle prediction must have horizon() + 1 points; extra
  // obstacles beyond max_obstacles() are ignored. Throws std::invalid_argument
  // if x0's vx is below kMinStableVx (no solve).
  Input solve(const State &x0, const std::vector<RefPoint> &ref,
              const std::vector<ObstaclePrediction> &obstacles);

  int status() const {
    return status_;
  } // acados status of the last solve, 0 = success

  // acados statistics of the last solve (one RTI step).
  struct Stats {
    int qp_iter;
    double time_tot_ms, time_lin_ms, time_qp_ms;
  };
  Stats stats() const;

private:
  nmpc_solver_capsule *capsule_;
  bool initialized_ = false;
  int status_ = 0;
};

// Reference sampled `age` s later (#21): point k at age + k dt, linear
// interpolation between the samples (psi along the shorter arc), linear
// extrapolation past the last one. A reference built from an older state than
// the solver's x0 otherwise starts behind the car, and the position cost holds
// the speed below the reference speed.
inline std::vector<RefPoint> shift_reference(const std::vector<RefPoint> &ref,
                                             double age, double dt) {
  if (ref.size() < 2 || !(age > 0.0))
    return ref;
  std::vector<RefPoint> out(ref.size());
  const int last = static_cast<int>(ref.size()) - 2; // last segment start
  for (std::size_t k = 0; k < ref.size(); ++k) {
    const double t = age / dt + static_cast<double>(k);
    const int i = std::min(static_cast<int>(t), last);
    const double f = t - i;
    const RefPoint &a = ref[i], &b = ref[i + 1];
    const double dpsi = std::remainder(b.psi - a.psi, 2.0 * M_PI);
    out[k] = {a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.psi + f * dpsi,
              a.v + f * (b.v - a.v)};
  }
  return out;
}

// Obstacle prediction sampled `age` s later (#23), as shift_reference: an
// obstacle built from older data than x0 otherwise lags where it really is.
inline ObstaclePrediction shift_prediction(const ObstaclePrediction &pred,
                                           double age, double dt) {
  if (pred.size() < 2 || !(age > 0.0))
    return pred;
  ObstaclePrediction out(pred.size());
  const int last = static_cast<int>(pred.size()) - 2;
  for (std::size_t k = 0; k < pred.size(); ++k) {
    const double t = age / dt + static_cast<double>(k);
    const int i = std::min(static_cast<int>(t), last);
    const double f = t - i;
    const Obstacle &a = pred[i], &b = pred[i + 1];
    out[k] = {a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.radius};
  }
  return out;
}

} // namespace nmpc_driving
