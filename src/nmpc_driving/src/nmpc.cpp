#include "nmpc_driving/nmpc.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include "acados_c/ocp_nlp_interface.h"
#include "acados_solver_nmpc.h"
#include "vehicle_params.hpp"

namespace nmpc_driving {

static_assert(NMPC_NX == 7 && NMPC_NU == 2,
              "regenerate the solver: state/input layout changed");
static_assert(NMPC_NY == 6 && NMPC_NYN == 4,
              "regenerate the solver: cost layout changed");

Nmpc::Nmpc() : capsule_(nmpc_acados_create_capsule()) {
  if (const int st = nmpc_acados_create(capsule_); st != 0) {
    nmpc_acados_free_capsule(capsule_);
    throw std::runtime_error("nmpc_acados_create failed with status " +
                             std::to_string(st));
  }
}

Nmpc::~Nmpc() {
  nmpc_acados_free(capsule_);
  nmpc_acados_free_capsule(capsule_);
}

int Nmpc::horizon() { return NMPC_N; }
int Nmpc::max_obstacles() { return NMPC_NP / 3; }

Input Nmpc::solve(const State &x0, const std::vector<RefPoint> &ref,
                  const std::vector<ObstaclePrediction> &obstacles) {
  if (!(x0[kVx] >= params::kVxMin)) { // NaN too
    throw std::invalid_argument("vx " + std::to_string(x0[kVx]) +
                                " m/s below vx_min " +
                                std::to_string(params::kVxMin) + " m/s");
  }
  if (static_cast<int>(ref.size()) != NMPC_N + 1) {
    throw std::invalid_argument("ref must have horizon() + 1 points");
  }
  const int n_obs =
      std::min(static_cast<int>(obstacles.size()), max_obstacles());
  for (int i = 0; i < n_obs; ++i) {
    if (static_cast<int>(obstacles[i].size()) != NMPC_N + 1) {
      throw std::invalid_argument(
          "each obstacle prediction must have horizon() + 1 points");
    }
  }
  auto *config = nmpc_acados_get_nlp_config(capsule_);
  auto *dims = nmpc_acados_get_nlp_dims(capsule_);
  auto *in = nmpc_acados_get_nlp_in(capsule_);
  auto *out = nmpc_acados_get_nlp_out(capsule_);

  State x = x0; // acados takes non-const pointers
  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "lbx", x.data());
  ocp_nlp_constraints_model_set(config, dims, in, out, 0, "ubx", x.data());

  // First call: no previous solution to warm-start from, start every node at
  // x0.
  if (!initialized_) {
    for (int k = 0; k <= NMPC_N; ++k)
      ocp_nlp_out_set(config, dims, out, in, k, "x", x.data());
    initialized_ = true;
  }

  for (int k = 0; k <= NMPC_N; ++k) {
    double p[NMPC_NP];
    for (int i = 0; i < NMPC_NP / 3; ++i) {
      const bool used = i < n_obs; // unused: far away, inside uh = 1e6
      p[3 * i] = used ? obstacles[i][k].x : 1e4;
      p[3 * i + 1] = used ? obstacles[i][k].y : 1e4;
      p[3 * i + 2] = used ? obstacles[i][k].radius : 0.0;
    }
    nmpc_acados_update_params(capsule_, k, p, NMPC_NP);
    double yref[NMPC_NY] = {ref[k].x, ref[k].y, ref[k].psi, ref[k].v, 0.0, 0.0};
    ocp_nlp_cost_model_set(config, dims, in, k, "yref",
                           yref); // stage N reads the first NYN
  }

  status_ = nmpc_acados_solve(capsule_);

  double u[NMPC_NU];
  ocp_nlp_out_get(config, dims, out, 0, "u", u);
  return {u[0], u[1]};
}

Nmpc::Stats Nmpc::stats() const {
  auto *solver = nmpc_acados_get_nlp_solver(capsule_);
  Stats s{};
  double t;
  ocp_nlp_get(solver, "qp_iter", &s.qp_iter);
  ocp_nlp_get(solver, "time_tot", &t);
  s.time_tot_ms = 1e3 * t;
  ocp_nlp_get(solver, "time_lin", &t);
  s.time_lin_ms = 1e3 * t;
  ocp_nlp_get(solver, "time_qp", &t);
  s.time_qp_ms = 1e3 * t;
  return s;
}

} // namespace nmpc_driving
