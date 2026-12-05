#!/usr/bin/python3
"""cmd (acceleration, steering rate) -> Gazebo AckermannSteering cmd_vel.

Before the first cmd it ramps the car up to `launch_speed` at accel_max (the
NMPC needs vx >= vx_min, and Gazebo spawns the car at rest). From the first
cmd on it integrates v += accel dt (clamped to the vehicle.yaml limits).

Steering: the Fortress plugin drives each steering joint at a speed equal to
its angle error (fixed proportional gain 1/s). Sending the target
delta_meas + steer_rate * 1 s makes the joints move at the commanded
steer_rate instead of lagging with a 1 s time constant.

Sends linear.x = v, angular.z = v tan(delta) / L, and republishes the
measured steer angle (mean of the two steering joints).
"""

import math
from pathlib import Path

import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

STEER_JOINTS = ("front_left_steering_joint", "front_right_steering_joint")
PLUGIN_STEER_GAIN = 1.0  # 1/s, hard-coded in the Fortress AckermannSteering


def vehicle_config() -> dict:
    share = Path(get_package_share_directory("nmpc_driving"))
    return yaml.safe_load((share / "config" / "vehicle.yaml").read_text())


class CmdAdapter(Node):
    def __init__(self):
        super().__init__("cmd_adapter")
        cfg = vehicle_config()
        veh, lim = cfg["vehicle"], cfg["limits"]
        self.dt = cfg["mpc"]["dt"]
        self.wheel_base = veh["lf"] + veh["lr"]
        self.steer_max, self.vx_min = lim["steer"], lim["vx_min"]
        self.accel_min, self.accel_max = lim["accel_min"], lim["accel_max"]
        self.launch_speed = self.declare_parameter("launch_speed", 10.0).value

        self.cmd = None  # latest (accel, steer_rate)
        self.vx = 0.0  # measured, for the hand-over
        self.steer = 0.0  # measured
        self.v = 0.0  # commanded speed
        self.active = False  # NMPC in charge

        self.create_subscription(AckermannDriveStamped, "cmd", self.on_cmd, 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(JointState, "joint_states", self.on_joints, 10)
        self.vel_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.steer_pub = self.create_publisher(Float64, "steer_angle", 10)
        self.create_timer(self.dt, self.tick)

    def on_cmd(self, m):
        self.cmd = (m.drive.acceleration, m.drive.steering_angle_velocity)
        if not self.active:
            self.active, self.v = True, self.vx
            self.get_logger().info(f"hand-over to NMPC at v = {self.v:.2f} m/s")

    def on_odom(self, m):
        self.vx = m.twist.twist.linear.x

    def on_joints(self, m):
        pos = [p for n, p in zip(m.name, m.position) if n in STEER_JOINTS]
        if len(pos) == len(STEER_JOINTS):
            self.steer = sum(pos) / len(pos)
            self.steer_pub.publish(Float64(data=self.steer))

    def tick(self):
        out = Twist()
        if not self.active:  # launch ramp, straight ahead
            self.v = min(self.launch_speed, self.v + self.accel_max * self.dt)
            delta = 0.0
        else:
            accel, steer_rate = self.cmd
            accel = min(self.accel_max, max(self.accel_min, accel))
            self.v = max(self.vx_min, self.v + accel * self.dt)
            delta = self.steer + steer_rate / PLUGIN_STEER_GAIN
        delta = min(self.steer_max, max(-self.steer_max, delta))
        out.linear.x = self.v
        out.angular.z = self.v * math.tan(delta) / self.wheel_base
        self.vel_pub.publish(out)


def main():
    rclpy.init()
    try:
        rclpy.spin(CmdAdapter())
    except KeyboardInterrupt:  # Ctrl-C on the launch
        pass


if __name__ == "__main__":
    main()
