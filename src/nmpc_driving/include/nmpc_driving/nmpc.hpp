#pragma once

#include <array>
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

  static int horizon();
  static int max_obstacles();

  // A static obstacle: the same circle at every node.
  static ObstaclePrediction stationary(const Obstacle &o) {
    return ObstaclePrediction(horizon() + 1, o);
  }

  // ref and every obstacle prediction must have horizon() + 1 points; extra
  // obstacles beyond max_obstacles() are ignored.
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

} // namespace nmpc_driving
