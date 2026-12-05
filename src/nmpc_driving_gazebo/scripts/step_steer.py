#!/usr/bin/python3
"""Step-steer identification of the axle cornering stiffness (#19).

Drives the car directly on cmd_vel (no NMPC, no cmd_adapter) through left
turns at each SPEEDS x LAT_ACC point: constant speed v and steer angle
atan(a_lat L / v^2). After SETTLE s of sim time at the point it averages
vx, vy, r (ground-truth odometry at the CoG) and the measured steer angle
delta (mean of the two steering joints) over AVERAGE s.

Fit, from the solver's model (generate_solver.py) at steady state
(vy' = r' = 0):
  Fyf cos(delta) = m vx r lr / L,   Fyr = m vx r lf / L
  alpha_f = delta - atan2(vy + lf r, vx),   alpha_r = -atan2(vy - lr r, vx)
and least squares through the origin per axle: c = sum(Fy alpha) / sum(alpha^2).
m, lf, lr come from vehicle.yaml.

Prints `STEP_STEER cf=... cr=... r2_front=... r2_rear=...`; `log_file`
(optional) gets one CSV row per point.
"""

import csv
import math
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

SPEEDS = (6.0, 8.0, 10.0)  # m/s, the scenarios' range
# m/s^2, left turns only: R = v^2 / a <= 67 m keeps the circles on the ground plane
LAT_ACC = (1.5, 2.5, 3.5)
SETTLE, AVERAGE = 4.0, 2.0  # s sim time; the plugin steers with a 1 s time constant
RAMP = 2.0  # m/s^2, speed changes between points
STEER_JOINTS = ("steer_fl_joint", "steer_fr_joint")


def fit(points, m, lf, lr):
    """points: (vx, vy, r, delta) at steady state -> (cf, cr, r2_front, r2_rear)."""
    L = lf + lr
    front, rear = [], []  # (alpha, Fy)
    for vx, vy, r, delta in points:
        front.append((delta - math.atan2(vy + lf * r, vx), m * vx * r * lr / (L * math.cos(delta))))
        rear.append((-math.atan2(vy - lr * r, vx), m * vx * r * lf / L))

    def ls(pairs):
        c = sum(a * f for a, f in pairs) / sum(a * a for a, _ in pairs)
        ss_res = sum((f - c * a) ** 2 for a, f in pairs)
        ss_tot = sum(f * f for _, f in pairs)  # model through the origin
        return c, 1.0 - ss_res / ss_tot

    (cf, r2f), (cr, r2r) = ls(front), ls(rear)
    return cf, cr, r2f, r2r


class StepSteer(Node):
    def __init__(self):
        super().__init__("step_steer")
        share = Path(get_package_share_directory("nmpc_driving"))
        veh = yaml.safe_load((share / "config" / "vehicle.yaml").read_text())["vehicle"]
        self.m, self.lf, self.lr = veh["mass"], veh["lf"], veh["lr"]
        self.log_file = self.declare_parameter("log_file", "").value
        self.sweep = [(v, a) for v in SPEEDS for a in LAT_ACC]
        self.i, self.t_start, self.t_prev = 0, None, None
        self.v = 0.0  # commanded speed
        self.odom = self.steer = self.sim_time = None
        self.samples, self.rows = [], []
        self.done = False

        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "odom", m), 10)
        self.create_subscription(JointState, "joint_states", self.on_joints, 10)
        self.create_subscription(
            Clock, "/clock", lambda m: setattr(self, "sim_time", m.clock.sec + 1e-9 * m.clock.nanosec), 10
        )
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_timer(0.02, self.tick)

    def on_joints(self, m):
        pos = [p for n, p in zip(m.name, m.position) if n in STEER_JOINTS]
        if len(pos) == len(STEER_JOINTS):
            self.steer = sum(pos) / len(pos)

    def tick(self):
        if self.done or self.odom is None or self.steer is None or self.sim_time is None:
            return
        t = self.sim_time
        dt = 0.0 if self.t_prev is None else t - self.t_prev
        self.t_prev = t
        v_target, a_lat = self.sweep[self.i]
        L = self.lf + self.lr
        self.v = min(self.v + RAMP * dt, v_target) if self.v < v_target else max(self.v - RAMP * dt, v_target)
        delta_cmd = math.atan(a_lat * L / v_target**2)
        self.pub.publish(Twist(linear=Vector3(x=self.v), angular=Vector3(z=self.v * math.tan(delta_cmd) / L)))
        if self.v != v_target:
            return
        if self.t_start is None:
            self.t_start = t
        if t - self.t_start < SETTLE:
            return
        tw = self.odom.twist.twist
        self.samples.append((tw.linear.x, tw.linear.y, tw.angular.z, self.steer))
        if t - self.t_start < SETTLE + AVERAGE:
            return
        mean = tuple(sum(s[k] for s in self.samples) / len(self.samples) for k in range(4))
        self.rows.append((v_target, a_lat, delta_cmd, *mean))
        self.get_logger().info(
            f"point v={v_target:.1f} a_lat={a_lat:.1f}: vx={mean[0]:.3f} vy={mean[1]:.4f} "
            f"r={mean[2]:.4f} delta={mean[3]:.4f} (cmd {delta_cmd:.4f}), {len(self.samples)} samples"
        )
        self.samples, self.t_start = [], None
        self.i += 1
        if self.i == len(self.sweep):
            self.finish()

    def finish(self):
        self.pub.publish(Twist())
        cf, cr, r2f, r2r = fit([row[3:] for row in self.rows], self.m, self.lf, self.lr)
        if self.log_file:
            with open(self.log_file, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["v_target", "a_lat_target", "delta_cmd", "vx", "vy", "r", "delta"])
                w.writerows([[f"{x:.5f}" for x in row] for row in self.rows])
        self.get_logger().info(f"STEP_STEER cf={cf:.0f} cr={cr:.0f} r2_front={r2f:.4f} r2_rear={r2r:.4f}")
        self.done = True


def main():
    rclpy.init()
    node = StepSteer()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
