# nmpc-driving

NMPC trajectory tracking with obstacle avoidance for a dynamic bicycle model,
built on [acados](https://github.com/acados/acados) and packaged as a ROS 2
(ament_cmake) C++ library. It is tested closed-loop in Gazebo on an Audi R8
model.

![Crossing obstacle at 10 m/s](docs/demo/crossing.gif)

| Scenario | What it shows | KPIs (one headless Gazebo run) |
| --- | --- | --- |
| [crossing](docs/demo/crossing.gif) | Avoiding an obstacle that crosses the lane at 10 m/s | min clearance 0.364 m, peak lat. accel 5.2 m/s^2, final speed 10.0 m/s |
| [curve_aware](docs/demo/curve_aware.gif) | Speed target capped by a 2 m/s^2 lateral-acceleration budget | peak lat. accel 2.12 m/s^2, lateral RMS 0.056 m, heading error max 0.081 rad |
| [curve_camera](docs/demo/curve_camera.gif) | Camera lane reference: lane mask -> ground-plane cubic -> NMPC reference | lateral RMS 0.057 m, lateral max 0.156 m, peak lat. accel 2.79 m/s^2 |

- Every `pixi run test` runs a closed-loop KPI suite: a gtest plant model and
  headless Gazebo scenarios (lane, crossing, speed profile, curves, camera
  lane) checked for clearance, tracking, lateral acceleration and jerk. The
  README numbers are ranges over 5 runs.
- The solver runs one SQP-RTI step per 50 ms tick, p99 3.1 ms against a 10 ms
  budget (AMD 7840U, N = 40, implicit Radau IIA integrator). Tyre stiffness
  comes from a step-steer identification run (cf = 741k, cr = 1.18M N/rad).
- Per-tick logging inside the solver node found three timing bugs. The
  reference arrived 40-60 ms old and held the car 0.4 m/s slow (#21); obstacle
  predictions of the same age cost 3-5 cm of clearance (#23); and an explicit
  integrator, unstable below 5.85 m/s, hung the QP solver, traced with gdb
  (#24, #29).
