# nmpc-driving

NMPC trajectory tracking with obstacle avoidance for a dynamic bicycle model,
built on [acados](https://github.com/acados/acados) and packaged as a ROS 2
(ament_cmake) C++ library.

![Camera lane reference on the curve route](docs/demo/curve_camera.gif)

| Scenario                                   | What it shows                                                            | KPIs (one headless Gazebo run)                                               |
| ------------------------------------------ | ------------------------------------------------------------------------ | ---------------------------------------------------------------------------- |
| [crossing](docs/demo/crossing.gif)         | Avoiding an obstacle that crosses the lane at 10 m/s                     | min clearance 0.364 m, peak lat. accel 5.2 m/s^2, final speed 10.0 m/s       |
| [curve_aware](docs/demo/curve_aware.gif)   | Speed target capped by a 2 m/s^2 lateral-acceleration budget             | peak lat. accel 2.12 m/s^2, lateral RMS 0.056 m, heading error max 0.081 rad |
| [curve_camera](docs/demo/curve_camera.gif) | Camera lane reference: lane mask -> ground-plane cubic -> NMPC reference | lateral RMS 0.057 m, lateral max 0.156 m, peak lat. accel 2.79 m/s^2         |

## Model

- State: `x = [X, Y, psi, vx, vy, r, delta]` (world pose, body velocities, yaw
  rate, steer angle)
- Input: `u = [accel, steer_rate]`
- Tires: linear cornering stiffness, slip angles from `atan2` (valid for
  `vx >= vx_min` = 1 m/s; `Nmpc::solve` refuses slower states). Integrator:
  Radau IIA (implicit, 2 stages, one step per node), stable at any speed; the
  earlier explicit RK4 hung the solver below 5.85 m/s (#24, #29)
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

| Direction | Topic         | Type                                    | Content                                                               |
| --------- | ------------- | --------------------------------------- | --------------------------------------------------------------------- |
| sub       | `odom`        | `nav_msgs/Odometry`                     | X, Y, psi (pose, world frame); vx, vy, r (twist, body frame)          |
| sub       | `steer_angle` | `std_msgs/Float64`                      | measured road-wheel angle delta, rad                                  |
| sub       | `reference`   | `nmpc_driving_msgs/Reference`           | N+1 `ReferencePoint` (x, y, psi, v); point k at header.stamp + k * dt |
| sub       | `obstacles`   | `nmpc_driving_msgs/ObstaclePredictions` | per obstacle: N+1 `Circle` (x, y, radius incl. half-width and margin) |
| pub       | `cmd`         | `ackermann_msgs/AckermannDriveStamped`  | `drive.acceleration` (m/s^2), `drive.steering_angle_velocity` (rad/s) |

## Gazebo

Closed loop against the Audibot (Audi R8,
[robustify/audibot](https://github.com/robustify/audibot), BSD-2-Clause,
vendored in `models/audibot`) in Gazebo Fortress (`src/nmpc_driving_gazebo`):
the same lane and crossing scenarios as the gtest, plus speed, curve and
curve_aware, with Gazebo's contact physics instead of the solver's linear tires.

```sh
ros2 launch nmpc_driving_gazebo sim.launch.py scenario:=lane      # or crossing | speed | curve | curve_aware | curve_camera; gui:=false for headless
```

The car is driven by the built-in `AckermannSteering` system (Audibot's own
plugin needs gz-sim Harmonic). `cmd_adapter` ramps it to 10 m/s, then turns
`cmd` into the plugin's speed and yaw-rate command; `scenario_node` starts the
run when the car passes x = 0, publishes the reference and obstacle prediction,
and prints the KPIs. `pixi run test` runs all five scenarios headless and checks
clearance >= 0, no acados status warning, `cmd` at 20 Hz +/- 5 %, final speed 10
+/- 0.5 m/s, real-time factor >= 0.9, and the speed/curve limits.

Vehicle model (#19): `vehicle.yaml` mass, yaw inertia, lf and lr are summed from
the Audibot SDF (derivation in the file). The cornering stiffness comes from a
step-steer run (`scenario:=step_steer`: open loop, 9 left-turn points at 6-10
m/s and 1.5-3.5 m/s^2, per-axle least squares on the steady-state slip angles,
[docs/sysid/step_steer-audibot.csv](docs/sysid/step_steer-audibot.csv)): cf =
741k, cr = 1.18M N/rad (R^2 0.82 / 0.88). Gazebo's rigid wheel contact is
near-kinematic (slip ~1e-3 rad), so the tires are about 10x stiffer than the old
80k guess; the solver now takes 5 RK4 steps per interval (1 step was unstable),
which raised the gtest solve time from 1.0 to 2.8 ms p50 (p99 4.4 ms, budget 10
ms). Since #29 one implicit Radau IIA step per interval replaces them (stable at
any speed, bench p99 3.1 ms). Half-width for clearance and keep-out: 0.98 m
(Audibot body), was 0.9 m.

Box car = the generated box car with the old parameters (#10, #13, #14);
Audibot: min - max over 5 headless runs per scenario
(`logs/runs-21-after-*.log`; lane and crossing: `logs/runs-23/fix-*.log`).

Reference age (#21): `nmpc_node` resamples the reference at (odom stamp -
reference stamp) + k dt, so a reference built from an older odom sample no
longer starts behind the car. Unshifted, 3 of 5 headless speed runs held 0.3-0.4
m/s low; in 4 instrumented low runs the solver saw the reference 40-60 ms old
(car 0.2-0.6 m past its first point). With the shift, lane and crossing finish
at 10 m/s instead of 9.6.

Obstacle age (#23): the shift removed a 0.2-0.45 m lag that had braked the car,
so it now reaches the obstacle 3-6 % faster. Lateral acceleration rises about as
v^2, and on crossing the solver then passes in front of the moving obstacle (4
of 5 runs) instead of behind it. The obstacle circles were as old as the
reference but not shifted, so in front of the obstacle the car kept 0.32-0.35 m
clearance. `nmpc_node` now resamples them the same way (obstacle odom stamp,
`shift_prediction`), and clearance is back in the before-#21 range (0.341 -
0.405 m over 5 runs). Lateral acceleration and jerk overlap the before-#21
ranges and stay a little higher on lane, from the higher speed. Lane jerk varies
1-2 m/s^3 between identical 5-run batches. `log_ticks:=true` prints one `TICK`
line per solve (input ages, x0, ref[0], obstacle 0, command).

| Scenario | Run             | min clearance [m] | lateral RMS [m] | max lat. accel [m/s^2] | p95 lat. jerk [m/s^3] | final speed [m/s] |
| -------- | --------------- | ----------------- | --------------- | ---------------------- | --------------------- | ----------------- |
| lane     | gtest, box car  | 0.355             | 0.109           | 4.37                   | 8.22                  | 10.00             |
| lane     | gtest, Audibot  | 0.354             | 0.079           | 5.05                   | 8.09                  | 10.00             |
| lane     | Gazebo, box car | 0.31              | 0.03            | 3.9 - 4.3              | 7.9 - 8.1             | 9.59 - 9.60       |
| lane     | Gazebo, Audibot | 0.352 - 0.370     | 0.068 - 0.072   | 5.53 - 6.10            | 10.0 - 12.4           | 10.01 - 10.02     |
| crossing | gtest, box car  | 0.353             |                 |                        |                       |                   |
| crossing | gtest, Audibot  | 0.351             |                 |                        |                       |                   |
| crossing | Gazebo, box car | 0.36              | 0.03            | 3.1 - 3.3              | 6.7 - 7.4             | 9.64 - 9.67       |
| crossing | Gazebo, Audibot | 0.348 - 0.379     | 0.062 - 0.068   | 4.62 - 5.79            | 8.6 - 12.4            | 10.02             |

| Scenario    | Car     | high / low hold [m/s] | lateral RMS / max [m]         | heading err max [rad] | peak lat. accel [m/s^2] | speed err RMS [m/s] |
| ----------- | ------- | --------------------- | ----------------------------- | --------------------- | ----------------------- | ------------------- |
| speed       | box car | 9.87 / 5.88           |                               |                       |                         | 0.180               |
| speed       | Audibot | 10.03 - 10.04 / 6.00  |                               |                       |                         | 0.082 - 0.084       |
| curve       | box car | 9.85 / 5.88           | 0.060 / 0.144                 | 0.094                 | 1.42                    | 0.188               |
| curve       | Audibot | 10.03 / 6.01          | 0.055 - 0.058 / 0.145 - 0.153 | 0.075 - 0.078         | 1.48 - 1.49             | 0.078 - 0.082       |
| curve_aware | box car | 9.96 / 7.07           | 0.092 / 0.188                 | 0.101                 | 2.08                    | 0.115               |
| curve_aware | Audibot | 10.03 - 10.04 / 7.14  | 0.055 - 0.056 / 0.142 - 0.143 | 0.080 - 0.081         | 2.12                    | 0.088 - 0.091       |

Clearances are measured to the half-width each run used (0.9 m box car, 0.98 m
Audibot), so the Audibot keeps about 8 cm more real gap at the same number.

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

Camera lane reference (#12, ground-truth stage):
`scenario:=curve_camera [speed:=8.0]` paints the curve route as two lane lines
3.5 m apart (segmentation label 1) and puts a front camera on the car (1.3 m
high, 10 deg down, 90 deg FOV, 640x360 at 20 Hz; RGB and ground-truth
segmentation). `lane_node.py` projects the lane mask (`lane_mask` topic) onto
the ground, fits a cubic to the midpoints of the two lines, continues it at the
end curvature and publishes the reference at the constant `speed`, stamped with
the image time. Odometry places the path in the world frame. The GUI shows both
camera images and the fitted path (yellow). The car starts from rest:
`nmpc_node` publishes nothing until the `cmd_adapter` launch ramp passes
`vx_min` (1 m/s). Headless runs, lateral error against the true route:

| speed [m/s] | lateral RMS / max [m] | heading err max [rad] | peak lat. accel [m/s^2] |
| ----------- | --------------------- | --------------------- | ----------------------- |
| 6           | 0.052 / 0.152         | 0.081                 | 1.53                    |
| 8           | 0.056 / 0.152         | 0.084                 | 2.80                    |
| 10          | 0.059 / 0.155         | 0.085                 | 4.58                    |

Box-car Gazebo ranges are over two headless runs. Fortress quirks the setup
works around: the plugin's velocity and acceleration limits also clamp the
yaw-rate command (so none are set), its steering is a fixed gain of 1/s (the
adapter commands measured angle + steer_rate x 1 s), and its wheel odometry
shares the ground-truth topic by default (moved to `wheel_odometry`).

## Solve time

Budget: p99 <= dt / 5 = 10 ms per RTI step. `pixi run bench <name> [note]` runs
the closed-loop lane scenario 20 times (3200 solves, N = 40) and writes
`docs/bench/<name>.csv` with the git hash, hardware and BLASFEO target.

| Hardware                           | BLASFEO           | Mode             | p50 [ms] | p99 [ms] | max [ms] | QP p50 / lin p50 [ms] | CSV                                                       |
| ---------------------------------- | ----------------- | ---------------- | -------- | -------- | -------- | --------------------- | --------------------------------------------------------- |
| AMD Ryzen 7 7840U                  | X64_INTEL_HASWELL | default governor | 0.98     | 2.13     | 3.32     | 0.33 / 0.62           | [pc-ryzen7840u](docs/bench/pc-ryzen7840u.csv)             |
| AMD Ryzen 7 7840U, Radau IIA (#29) | X64_INTEL_HASWELL | default governor | 2.67     | 3.11     | 3.52     | 0.34 / 2.33           | [pc-ryzen7840u-radau](docs/bench/pc-ryzen7840u-radau.csv) |
| Jetson Orin                        | pending (#3)      |                  |          |          |          |                       |                                                           |

The first PC row predates #19 (box-car model, 1 RK4 step); the Audibot solver
with 5 RK4 steps measured 2.87 / 4.24 ms p50 / p99 in the same bench. The Radau
row is the current solver: one implicit step per interval, so the linearization
(integration and sensitivities, 2.3 ms) is most of the time. QP iterations: mean
5.2, max 13 (cap 50). The benchmark prints how many solves reach the cap; it
should stay 0.

## License

MIT
