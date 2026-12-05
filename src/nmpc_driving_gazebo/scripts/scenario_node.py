#!/usr/bin/python3
"""Scenario for the Gazebo closed loop: the gtest's lane and crossing runs.

Waits until the car passes `start_x` at `start_speed` or more (the gtest
starts at x = 0), then for `duration` s publishes the
lane reference (y = 0 at 10 m/s) and the obstacle prediction (ground-truth
position, constant commanded velocity), drives the obstacle (crossing: +1 m/s
in y), and logs KPIs. Prints one `KPI ...` line at the end and exits.
"""

import math
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from nmpc_driving_msgs.msg import Circle, ObstaclePrediction, ObstaclePredictions
from nmpc_driving_msgs.msg import Reference, ReferencePoint
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

V_REF = 10.0  # m/s, as test/scenario.hpp
HALF_WIDTH = 0.9  # m
OBSTACLE_R = 1.0  # m, model radius
KEEP_OUT = OBSTACLE_R + HALF_WIDTH + 0.3  # m, solver keep-out radius (0.3 m buffer)
CROSSING_VY = 1.0  # m/s


def yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario_node")
        self.crossing = self.declare_parameter("scenario", "lane").value == "crossing"
        self.duration = self.declare_parameter("duration", 8.0).value
        self.start_speed = self.declare_parameter("start_speed", 9.9).value
        self.start_x = self.declare_parameter("start_x", 0.0).value
        share = Path(get_package_share_directory("nmpc_driving"))
        mpc = yaml.safe_load((share / "config" / "vehicle.yaml").read_text())["mpc"]
        self.dt, self.horizon = mpc["dt"], mpc["horizon"]

        self.car = self.obs = self.sim_time = None
        self.t0 = None  # (wall, sim) at run start
        self.ox0 = None
        self.kpi = dict(clearance=math.inf, lat_err=[], lat_acc=[], jerk=[])
        self.prev_ay = None

        self.create_subscription(Odometry, "odom", lambda m: setattr(self, "car", m), 10)
        self.create_subscription(Odometry, "obstacle/odom", lambda m: setattr(self, "obs", m), 10)
        self.create_subscription(
            Clock, "/clock", lambda m: setattr(self, "sim_time", m.clock.sec + 1e-9 * m.clock.nanosec), 10
        )
        self.ref_pub = self.create_publisher(Reference, "reference", 1)
        self.obs_pub = self.create_publisher(ObstaclePredictions, "obstacles", 1)
        self.obs_vel_pub = self.create_publisher(Twist, "obstacle/cmd_vel", 1)
        self.create_timer(self.dt, self.tick)
        self.done = False

    def tick(self):
        if self.car is None or self.obs is None or self.sim_time is None:
            return
        p, tw = self.car.pose.pose, self.car.twist.twist
        x, y, vx, r = p.position.x, p.position.y, tw.linear.x, tw.angular.z
        if self.t0 is None:
            if vx < self.start_speed or x < self.start_x:
                return
            self.t0 = (self.get_clock().now().nanoseconds * 1e-9, self.sim_time)
            self.ox0 = self.obs.pose.pose.position.x
            self.get_logger().info(f"run start at x = {x:.2f} m, y = {y:.2f} m, v = {vx:.2f} m/s")

        vy_obs = CROSSING_VY if self.crossing else 0.0
        self.obs_vel_pub.publish(Twist(linear=Vector3(y=vy_obs)))

        stamp = self.get_clock().now().to_msg()
        ref = Reference()
        ref.header.stamp = stamp
        ref.points = [
            ReferencePoint(x=x + V_REF * self.dt * k, y=0.0, psi=0.0, v=V_REF)
            for k in range(self.horizon + 1)
        ]
        self.ref_pub.publish(ref)

        ox, oy = self.obs.pose.pose.position.x, self.obs.pose.pose.position.y
        pred = ObstaclePrediction(
            circles=[
                Circle(x=ox, y=oy + vy_obs * self.dt * k, radius=KEEP_OUT)
                for k in range(self.horizon + 1)
            ]
        )
        obs = ObstaclePredictions(obstacles=[pred])
        obs.header.stamp = stamp
        self.obs_pub.publish(obs)

        k = self.kpi
        k["clearance"] = min(k["clearance"], math.hypot(x - ox, y - oy) - OBSTACLE_R - HALF_WIDTH)
        ay = vx * r  # steady-state lateral acceleration, body frame
        k["lat_acc"].append(abs(ay))
        if self.prev_ay is not None:
            k["jerk"].append(abs(ay - self.prev_ay) / self.dt)
        self.prev_ay = ay
        if x > self.ox0 + 25.0:
            k["lat_err"].append(y)

        wall = self.get_clock().now().nanoseconds * 1e-9 - self.t0[0]
        if wall >= self.duration:
            self.report(vx, wall)

    def report(self, vx, wall):
        k = self.kpi
        rms = math.sqrt(sum(e * e for e in k["lat_err"]) / len(k["lat_err"])) if k["lat_err"] else math.nan
        jerk = sorted(k["jerk"])
        p95 = jerk[int(0.95 * (len(jerk) - 1))] if jerk else math.nan
        rtf = (self.sim_time - self.t0[1]) / wall
        self.get_logger().info(
            f"KPI scenario={'crossing' if self.crossing else 'lane'} "
            f"min_clearance={k['clearance']:.3f} lateral_rms={rms:.3f} "
            f"max_lat_acc={max(k['lat_acc']):.3f} p95_lat_jerk={p95:.3f} "
            f"final_speed={vx:.3f} rtf={rtf:.3f}"
        )
        self.done = True


def main():
    rclpy.init()
    node = Scenario()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
