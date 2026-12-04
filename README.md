# nmpc-driving

NMPC trajectory tracking with obstacle avoidance for a dynamic bicycle model,
built on [acados](https://github.com/acados/acados) and packaged as a ROS 2
(ament_cmake) C++ library.

## Model

- State: `x = [X, Y, psi, vx, vy, r, delta]` (world pose, body velocities, yaw
  rate, steer angle)
- Input: `u = [accel, steer_rate]`
- Tires: linear cornering stiffness, slip angles from `atan2` (valid for
  `vx >= vx_min`)
- Obstacles: up to `max_obstacles` keep-out circles `[ox, oy, R]`, one per
  shooting node (a predicted trajectory, so moving obstacles work;
  `Nmpc::stationary()` repeats one circle for a static obstacle), enforced as
  soft constraints (L1 + L2 slack penalty, in metres)
- Cost: linear least squares on `[X, Y, psi, vx, accel, steer_rate]`

Vehicle parameters, limits, horizon and weights live in
`src/nmpc_driving/config/vehicle.yaml`, the single source of truth for both the
solver and the test plant. Changing it requires regenerating the solver.

## Layout

```text
extern/acados                      acados (git submodule)
src/nmpc_driving/
  config/vehicle.yaml              model, limits, MPC settings
  scripts/generate_solver.py       CasADi model -> acados C code in generated/
  include/, src/nmpc.cpp           C++ wrapper: Nmpc::solve(x0, ref, obstacles)
  test/                            closed-loop gtest against a simulated plant
```

## Build

Python codegen runs in a [pixi](https://pixi.sh) env; ROS 2, CMake and the
compiler come from the system (`/opt/ros/$ROS_DISTRO`).

```sh
pixi run deps      # init the acados submodule
pixi run acados    # build acados (Jetson: pixi run acados ARMV8A_ARM_CORTEX_A57)
pixi run codegen   # generate the solver from vehicle.yaml
pixi run build     # colcon build
pixi run test      # colcon test (closed-loop tracking + avoidance)
```

## Solve time

Budget: p99 <= dt / 5 = 10 ms per RTI step. `pixi run bench <name> [note]` runs
the closed-loop lane scenario 20 times (3200 solves, N = 40) and writes
`docs/bench/<name>.csv` with the git hash, hardware and BLASFEO target.

| Hardware          | BLASFEO           | Mode             | p50 [ms] | p99 [ms] | max [ms] | QP p50 / lin p50 [ms] | CSV                                           |
| ----------------- | ----------------- | ---------------- | -------- | -------- | -------- | --------------------- | --------------------------------------------- |
| AMD Ryzen 7 7840U | X64_INTEL_HASWELL | default governor | 0.98     | 2.13     | 3.32     | 0.33 / 0.62           | [pc-ryzen7840u](docs/bench/pc-ryzen7840u.csv) |
| Jetson Orin       | pending (#3)      |                  |          |          |          |                       |                                               |

QP iterations: mean 5.2, max 13 (cap 50). The benchmark prints how many solves
reach the cap; it should stay 0.

## License

MIT
