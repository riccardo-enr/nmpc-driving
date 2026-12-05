"""Generate the acados NMPC solver (C code) for the dynamic bicycle model.

State x = [X, Y, psi, vx, vy, r, delta]   (world pose, body velocities, yaw rate, steer)
Input u = [accel, steer_rate]
Param p = [ox, oy, R] per obstacle        (keep-out circle, R = obstacle + margin)

Writes generated/ (acados C code) and generated/vehicle_params.hpp (for the test plant).
"""

import shutil
import sys
from pathlib import Path

import casadi as ca
import numpy as np
import yaml
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

PKG = Path(__file__).resolve().parents[1]
OUT = PKG / "generated"
NAME = "nmpc"


def bicycle_model(veh: dict, n_obs: int) -> AcadosModel:
    m, iz, lf, lr, cf, cr = (
        veh[k] for k in ("mass", "yaw_inertia", "lf", "lr", "cf", "cr")
    )
    X, Y, psi, vx, vy, r, delta = (
        ca.SX.sym(n) for n in ("X", "Y", "psi", "vx", "vy", "r", "delta")
    )
    accel, steer_rate = ca.SX.sym("accel"), ca.SX.sym("steer_rate")

    alpha_f = delta - ca.atan2(vy + lf * r, vx)
    alpha_r = -ca.atan2(vy - lr * r, vx)
    fyf, fyr = cf * alpha_f, cr * alpha_r

    f = ca.vertcat(
        vx * ca.cos(psi) - vy * ca.sin(psi),
        vx * ca.sin(psi) + vy * ca.cos(psi),
        r,
        accel - fyf * ca.sin(delta) / m + vy * r,
        (fyf * ca.cos(delta) + fyr) / m - vx * r,
        (lf * fyf * ca.cos(delta) - lr * fyr) / iz,
        steer_rate,
    )

    p = ca.SX.sym("p", 3 * n_obs)
    # distance (not squared) so the slack is in metres; eps keeps sqrt smooth
    h = [
        ca.sqrt((X - p[3 * i]) ** 2 + (Y - p[3 * i + 1]) ** 2 + 1e-6) - p[3 * i + 2]
        for i in range(n_obs)
    ]

    model = AcadosModel()
    model.name = NAME
    model.x = ca.vertcat(X, Y, psi, vx, vy, r, delta)
    model.u = ca.vertcat(accel, steer_rate)
    model.p = p
    model.f_expl_expr = f
    model.xdot = ca.SX.sym("xdot", 7)
    model.f_impl_expr = model.xdot - f  # implicit integrators (#29)
    model.con_h_expr = ca.vertcat(*h)
    return model


def build_ocp(cfg: dict) -> AcadosOcp:
    lim, mpc = cfg["limits"], cfg["mpc"]
    n_obs = mpc["max_obstacles"]
    ocp = AcadosOcp()
    ocp.model = bicycle_model(cfg["vehicle"], n_obs)
    nx, nu = 7, 2

    # LINEAR_LS on y = [X, Y, psi, vx, accel, steer_rate], terminal on [X, Y, psi, vx]
    ny, ny_e = 6, 4
    vx_sel = np.zeros((ny, nx))
    vx_sel[0, 0] = vx_sel[1, 1] = vx_sel[2, 2] = vx_sel[3, 3] = 1.0
    vu_sel = np.zeros((ny, nu))
    vu_sel[4, 0] = vu_sel[5, 1] = 1.0
    w = np.diag(mpc["weights"])
    ocp.cost.cost_type = ocp.cost.cost_type_e = "LINEAR_LS"
    ocp.cost.Vx, ocp.cost.Vu, ocp.cost.W = vx_sel, vu_sel, w
    ocp.cost.Vx_e = vx_sel[:ny_e, :]
    ocp.cost.W_e = mpc["terminal_scale"] * w[:ny_e, :ny_e]
    ocp.cost.yref, ocp.cost.yref_e = np.zeros(ny), np.zeros(ny_e)

    c = ocp.constraints
    c.x0 = np.array([0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0])
    c.idxbu = np.array([0, 1])
    c.lbu = np.array([lim["accel_min"], -lim["steer_rate"]])
    c.ubu = np.array([lim["accel_max"], lim["steer_rate"]])
    c.idxbx = np.array([3, 6])  # vx, delta
    c.lbx = np.array([lim["vx_min"], -lim["steer"]])
    c.ubx = np.array([1e3, lim["steer"]])
    c.lh = np.zeros(n_obs)
    c.uh = 1e6 * np.ones(n_obs)
    c.idxsh = np.arange(n_obs)  # every obstacle constraint is soft
    ocp.cost.zl = mpc["slack_l1"] * np.ones(n_obs)
    ocp.cost.Zl = mpc["slack_l2"] * np.ones(n_obs)
    # The upper bound (uh) is never active, but a zero-cost upper slack leaves
    # the QP without curvature in that direction and HPIPM never converges (#6).
    ocp.cost.zu = mpc["slack_l1"] * np.ones(n_obs)
    ocp.cost.Zu = mpc["slack_l2"] * np.ones(n_obs)

    # unused obstacle slots sit far away
    ocp.parameter_values = np.tile([1e6, 1e6, 0.0], n_obs)

    so = ocp.solver_options
    so.N_horizon = mpc["horizon"]
    so.tf = mpc["horizon"] * mpc["dt"]
    so.nlp_solver_type = "SQP_RTI"
    so.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    so.hessian_approx = "GAUSS_NEWTON"
    # tire time constant m vx / (cf + cr) is ~9 ms at 10 m/s (#19 fit) and
    # shrinks with vx: explicit RK4 (5 steps of 10 ms) was unstable below
    # 5.85 m/s (NaN QP data, HPIPM hung, #24). Radau IIA is L-stable at any
    # step: one 50 ms step per node, stable down to vx_min, p99 3.7 ms (#29).
    so.integrator_type = "IRK"
    so.collocation_type = "GAUSS_RADAU_IIA"
    so.sim_method_num_stages = 2
    so.sim_method_num_steps = 1

    ocp.name = NAME  # else acados names files ocp_<model>_<hash>
    ocp.code_gen_options.code_export_directory = str(OUT)
    ocp.code_gen_options.json_file = str(OUT / f"{NAME}_ocp.json")
    return ocp


def write_params_header(cfg: dict) -> None:
    veh, lim, mpc = cfg["vehicle"], cfg["limits"], cfg["mpc"]
    vals = {
        "kMass": veh["mass"],
        "kYawInertia": veh["yaw_inertia"],
        "kLf": veh["lf"],
        "kLr": veh["lr"],
        "kCf": veh["cf"],
        "kCr": veh["cr"],
        "kSteerMax": lim["steer"],
        "kSteerRateMax": lim["steer_rate"],
        "kAccelMin": lim["accel_min"],
        "kAccelMax": lim["accel_max"],
        "kVxMin": lim["vx_min"],
        "kDt": mpc["dt"],
    }
    lines = [
        "// Generated by scripts/generate_solver.py from config/vehicle.yaml. Do not edit.",
        "#pragma once",
        "namespace nmpc_driving::params {",
    ]
    lines += [f"inline constexpr double {k} = {v!r};" for k, v in vals.items()]
    lines += ["}  // namespace nmpc_driving::params", ""]
    (OUT / "vehicle_params.hpp").write_text("\n".join(lines))


def main() -> int:
    cfg = yaml.safe_load((PKG / "config" / "vehicle.yaml").read_text())
    shutil.rmtree(OUT, ignore_errors=True)  # stale solvers would be globbed by CMake
    OUT.mkdir()
    AcadosOcpSolver.generate(build_ocp(cfg))
    write_params_header(cfg)
    print(f"solver code in {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
