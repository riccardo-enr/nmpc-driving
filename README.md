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
  src/nmpc_node.cpp                ROS 2 node around Nmpc::solve
  bench/                           solve-time benchmark
  test/                            closed-loop gtest and node launch test (fake plant)
src/nmpc_driving_msgs/             Reference and ObstaclePredictions messages
src/nmpc_driving_gazebo/           Gazebo Fortress car, world, adapter, scenario, launch
```

## Build

Python codegen runs in a [pixi](https://pixi.sh) env; ROS 2, CMake and the
compiler come from the system (`/opt/ros/$ROS_DISTRO`).

```sh
pixi run deps      # init the acados submodule
pixi run acados    # build acados (Jetson: pixi run acados ARMV8A_ARM_CORTEX_A57)
pixi run codegen   # generate the solver from vehicle.yaml
pixi run build     # colcon build
pixi run test      # colcon test (closed-loop gtest + node launch test)
```

## ROS 2 node

```sh
source install/setup.bash
ros2 run nmpc_driving nmpc_node
```

One RTI step per timer tick (dt = 0.05 s, 20 Hz). Nothing is published until
`odom`, `steer_angle` and `reference` have all arrived; `obstacles` is optional.
A non-zero acados status logs a throttled warning and the RTI output is still
published.

| Direction | Topic         | Type                                    | Content                                                                |
| --------- | ------------- | --------------------------------------- | ---------------------------------------------------------------------- |
| sub       | `odom`        | `nav_msgs/Odometry`                     | X, Y, psi (pose, world frame); vx, vy, r (twist, body frame)           |
| sub       | `steer_angle` | `std_msgs/Float64`                      | measured road-wheel angle delta, rad                                   |
| sub       | `reference`   | `nmpc_driving_msgs/Reference`           | N+1 `ReferencePoint` (x, y, psi, v); point k is k * dt after the solve |
| sub       | `obstacles`   | `nmpc_driving_msgs/ObstaclePredictions` | per obstacle: N+1 `Circle` (x, y, radius incl. half-width and margin)  |
| pub       | `cmd`         | `ackermann_msgs/AckermannDriveStamped`  | `drive.acceleration` (m/s^2), `drive.steering_angle_velocity` (rad/s)  |

## Gazebo

Closed loop against a Gazebo Fortress car (`src/nmpc_driving_gazebo`): the same
lane and crossing scenarios as the gtest, with Gazebo's contact physics instead
of the solver's linear tires.

```sh
ros2 launch nmpc_driving_gazebo sim.launch.py scenario:=lane      # or crossing; gui:=false for headless
```

The car is rendered from `vehicle.yaml` and driven by the built-in
`AckermannSteering` system. `cmd_adapter` ramps it to 10 m/s, then turns `cmd`
into the plugin's speed and yaw-rate command; `scenario_node` starts the run
when the car passes x = 0, publishes the reference and obstacle prediction, and
prints the KPIs after 8 s. `pixi run test` runs both scenarios headless and
checks clearance >= 0, no acados status warning, `cmd` at 20 Hz +/- 5 %, final
speed 10 +/- 0.5 m/s and real-time factor >= 0.9.

| Scenario | Run    | min clearance [m] | lateral RMS [m] | max lat. accel [m/s^2] | p95 lat. jerk [m/s^3] | final speed [m/s] |
| -------- | ------ | ----------------- | --------------- | ---------------------- | --------------------- | ----------------- |
| lane     | gtest  | 0.355             | 0.109           | 4.37                   | 8.22                  | 10.00             |
| lane     | Gazebo | 0.31              | 0.03            | 3.9 - 4.3              | 7.9 - 8.1             | 9.59 - 9.60       |
| crossing | gtest  | 0.353             |                 |                        |                       |                   |
| crossing | Gazebo | 0.36              | 0.03            | 3.1 - 3.3              | 6.7 - 7.4             | 9.64 - 9.67       |

Curve-aware speed (#15): same route (straight, 90 deg left bend of R = 25.5 m,
straight), headless runs. Fixed-target is the #14 profile (10 -> 6 -> 10 m/s by
distance, the bend sits in the 6 m/s hold). Curve-aware caps the speed at
sqrt(a_lat R) = 7.1 m/s for a 2.0 m/s^2 budget, brakes at 2 m/s^2 to reach it at
the bend entry and accelerates at 1.5 m/s^2 from the exit
(`scenario:=curve_aware [a_lat:=2.0]`).

| Run          | bend speed [m/s] | peak lat. accel [m/s^2] | lateral RMS / max [m] | heading err max [rad] | run time [s] |
| ------------ | ---------------- | ----------------------- | --------------------- | --------------------- | ------------ |
| fixed-target | 5.88             | 1.42                    | 0.060 / 0.144         | 0.094                 | 18.19        |
| curve-aware  | 7.07             | 2.08                    | 0.092 / 0.188         | 0.101                 | 16.41        |

Curve-aware drives the bend 1.2 m/s faster and finishes the same 142 m 1.8 s (10
%) sooner, at the cost of the full lateral budget (2.08 vs 2.0 m/s^2) and
slightly larger tracking error, still inside the curve test limits.

Gazebo ranges are over two headless runs. Fortress quirks the setup works
around: the plugin's velocity and acceleration limits also clamp the yaw-rate
command (so none are set), its steering is a fixed gain of 1/s (the adapter
commands measured angle + steer_rate x 1 s), and its wheel odometry shares the
ground-truth topic by default (moved to `wheel_odometry`).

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
