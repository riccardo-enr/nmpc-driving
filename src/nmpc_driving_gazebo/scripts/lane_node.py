#!/usr/bin/python3
"""Camera lane reference for the NMPC (#12).

lane_mask (sensor_msgs/Image, label per pixel in channel 0) + odom -> reference.

Per image: every row with exactly two runs of `label` pixels (the left and the
right lane line) gives one centre point, the midpoint of the two runs projected
onto the flat ground (z = 0) through the pinhole camera. A cubic y(x)
(car frame, x forward, y left) is fitted to the centre points, sampled from
just behind the car to the farthest point seen, and then continued as an arc
at the cubic's end curvature out to the horizon length.
The path goes to the world frame with the odom pose nearest the image stamp,
and profile_reference samples it at the constant `speed`, stamped with the
image time (nmpc_node shifts it by its age, #21).

The mask topic is generic: the ground-truth segmentation camera feeds it in
the ground-truth stage, a learned model in the learned one.
"""

import math
import subprocess
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from scenario_node import ConstantProfile, profile_reference, yaw
from sensor_msgs.msg import Image

from nmpc_driving_msgs.msg import Reference

MAX_RANGE = 30.0  # m, centre points farther than this are dropped (lines ~1 px wide)
MIN_POINTS = 6  # centre points needed for a fit
DEGREE = 3  # y(x) polynomial: a quadratic cannot follow straight-then-arc (0.4 m off)
BEHIND = 3.0  # m, the path starts this far behind the car origin
DS = 0.5  # m, path sampling step
MARKER_PERIOD = 5  # images between marker updates


class Camera:
    """Pinhole camera at (x, 0, h) in the car frame (h above the ground),
    pitched down by `pitch`, Gazebo convention (x forward, y left, z up;
    image u right, v down, centre at the middle of the image)."""

    def __init__(self, x, h, pitch, hfov, width, height):
        self.x, self.h, self.width, self.height = x, h, width, height
        self.f = (width / 2.0) / math.tan(hfov / 2.0)
        self.cu, self.cv = (width - 1) / 2.0, (height - 1) / 2.0
        self.c, self.s = math.cos(pitch), math.sin(pitch)

    def ground(self, u, v):
        """Car-frame ground points (x, y) of pixels (u, v); NaN above the horizon."""
        u, v = np.asarray(u, float), np.asarray(v, float)
        dy, dz = -(u - self.cu) / self.f, -(v - self.cv) / self.f
        rx, rz = self.c + self.s * dz, -self.s + self.c * dz  # pitch about y
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(rz < 0.0, self.h / -rz, np.nan)
        return np.stack([self.x + t * rx, t * dy], axis=-1)

    def pixel(self, x, y):
        """Inverse of ground: pixel (u, v) of car-frame ground points."""
        px, py, pz = np.asarray(x, float) - self.x, np.asarray(y, float), -self.h
        cx, cz = self.c * px - self.s * pz, self.s * px + self.c * pz  # undo pitch
        return self.cu - self.f * py / cx, self.cv - self.f * cz / cx


def centre_points(mask, cam: Camera, lane_width: float, tol: float = 1.0):
    """Car-frame centre points from a boolean mask: one per image row with
    exactly two runs whose ground distance is lane_width +/- tol."""
    pts = []
    for v in np.flatnonzero(mask.any(axis=1)):
        u = np.flatnonzero(mask[v])
        runs = np.split(u, np.flatnonzero(np.diff(u) > 1) + 1)
        if len(runs) != 2:
            continue
        a, b = cam.ground([runs[0].mean(), runs[1].mean()], [v, v])
        if np.isnan(a).any() or abs(np.linalg.norm(a - b) - lane_width) > tol:
            continue
        pts.append((a + b) / 2.0)
    pts = np.array(pts).reshape(-1, 2)
    return pts[pts[:, 0] <= MAX_RANGE]


def fit_path(pts, length: float):
    """Car-frame polyline (K, 2): the polynomial fit from -BEHIND to the farthest
    point, then an arc at its end curvature until the path is `length` m long.
    None when there are fewer than MIN_POINTS points."""
    if len(pts) < MIN_POINTS:
        return None
    poly = np.polynomial.Polynomial.fit(pts[:, 0], pts[:, 1], DEGREE)
    d1, d2 = poly.deriv(), poly.deriv(2)
    x_end = pts[:, 0].max()
    xs = np.arange(-BEHIND, x_end, DS)
    path = np.stack([xs, poly(xs)], axis=1)
    slope = d1(x_end)
    theta = math.atan(slope)
    kappa = d2(x_end) / (1.0 + slope**2) ** 1.5
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1).sum()
    n = max(int((length - seg) / DS), 0)
    p, ext = path[-1], []
    for _ in range(n):
        p = p + DS * np.array(
            [math.cos(theta + kappa * DS / 2), math.sin(theta + kappa * DS / 2)]
        )
        theta += kappa * DS
        ext.append(p)
    return np.vstack([path, *ext]) if ext else path


class LanePath:
    """World polyline with Route's pose(s) / project(x, y) interface."""

    def __init__(self, pts):
        self.pts = pts
        d = np.diff(pts, axis=0)
        self.seg = np.linalg.norm(d, axis=1)
        self.psi = np.arctan2(d[:, 1], d[:, 0])
        self.s = np.concatenate([[0.0], np.cumsum(self.seg)])

    def pose(self, s: float) -> tuple:
        """(x, y, psi) at arc length s; past the ends, along the end segments."""
        i = int(np.clip(np.searchsorted(self.s, s) - 1, 0, len(self.seg) - 1))
        t = (s - self.s[i]) / self.seg[i]
        x, y = self.pts[i] + t * (self.pts[i + 1] - self.pts[i])
        return float(x), float(y), float(self.psi[i])

    def project(self, x: float, y: float) -> tuple:
        """(s, lateral) of the nearest path point; lateral > 0 left of the path."""
        a, d = self.pts[:-1], np.diff(self.pts, axis=0)
        t = np.clip(((np.array([x, y]) - a) * d).sum(1) / self.seg**2, 0.0, 1.0)
        q = a + t[:, None] * d
        i = int(np.argmin(np.linalg.norm(q - [x, y], axis=1)))
        dx, dy = x - q[i, 0], y - q[i, 1]
        return float(self.s[i] + t[i] * self.seg[i]), math.cos(
            self.psi[i]
        ) * dy - math.sin(self.psi[i]) * dx


def stamp_s(stamp) -> float:
    return stamp.sec + 1e-9 * stamp.nanosec


class LaneNode(Node):
    def __init__(self):
        super().__init__("lane_node")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.cam = Camera(
            p("cam_x", 0.3),
            p("cam_h", 1.3),
            p("cam_pitch", 0.1745),
            p("hfov", 1.5708),
            p("width", 640),
            p("height", 360),
        )
        self.label, self.lane_width = p("label", 1), p("lane_width", 3.5)
        self.profile = ConstantProfile(p("speed", 8.0))
        self.draw = p("draw", False)
        # dataset collection (#25): shift the path left by a smooth random offset
        # of up to `perturb` m (two sines, phases from `seed`), so the camera also
        # sees the lane from off-centre and at an angle
        self.perturb = p("perturb", 0.0)
        rng = np.random.default_rng(p("seed", 0))
        self.phase = rng.uniform(0.0, 2.0 * math.pi, 2)
        share = Path(get_package_share_directory("nmpc_driving"))
        mpc = yaml.safe_load((share / "config" / "vehicle.yaml").read_text())["mpc"]
        self.dt, self.horizon = mpc["dt"], mpc["horizon"]
        self.length = self.profile.v_high * self.dt * self.horizon + 10.0
        self.odom = deque(maxlen=50)  # ~1 s at 50 Hz
        self.images, self.marker = 0, None
        self.latency = []  # ms, reference publish - image stamp (sim time, #25)
        self.create_subscription(Odometry, "odom", self.odom.append, 10)
        self.create_subscription(Image, "lane_mask", self.on_mask, 1)
        self.pub = self.create_publisher(Reference, "reference", 1)

    def on_mask(self, msg: Image):
        if not self.odom:
            return
        t = stamp_s(msg.header.stamp)
        od = min(self.odom, key=lambda o: abs(stamp_s(o.header.stamp) - t))
        if abs(stamp_s(od.header.stamp) - t) > 0.05:
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        mask = (
            img[:, : msg.width * (msg.step // msg.width) : msg.step // msg.width]
            == self.label
        )
        path = fit_path(centre_points(mask, self.cam, self.lane_width), self.length)
        if path is None:
            self.get_logger().warn("no lane fit", throttle_duration_sec=1.0)
            return
        if self.perturb:
            path[:, 1] += self.perturb * (
                0.6 * math.sin(0.5 * t + self.phase[0]) + 0.4 * math.sin(1.3 * t + self.phase[1])
            )
        pose = od.pose.pose
        X, Y, psi = pose.position.x, pose.position.y, yaw(pose.orientation)
        c, s = math.cos(psi), math.sin(psi)
        world = LanePath(
            np.stack(
                [
                    X + c * path[:, 0] - s * path[:, 1],
                    Y + s * path[:, 0] + c * path[:, 1],
                ],
                1,
            )
        )
        ref = Reference()
        ref.header.stamp = msg.header.stamp
        ref.points = profile_reference(
            self.profile, world, world.project(X, Y)[0], self.dt, self.horizon
        )
        self.pub.publish(ref)
        self.images += 1
        self.latency.append(
            (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds * 1e-6
        )
        if len(self.latency) % 20 == 0:
            self.get_logger().info(
                f"LATENCY mean_ms={np.mean(self.latency):.1f} "
                f"p95_ms={np.percentile(self.latency, 95):.1f} n={len(self.latency)}"
            )
        if self.draw and self.images % MARKER_PERIOD == 0:
            self.draw_path(world.pts)

    def draw_path(self, pts):
        """Yellow line strip of the fitted path; skips an update while the previous one runs."""
        if self.marker is not None and self.marker.poll() is None:
            return
        line = " ".join(f"point {{x: {x:.2f} y: {y:.2f} z: 0.05}}" for x, y in pts[::2])
        req = (
            'ns: "lane" id: 1 action: ADD_MODIFY type: LINE_STRIP '
            + line
            + " material {ambient {r: 1 g: 1 a: 1} diffuse {r: 1 g: 1 a: 1} emissive {r: 1 g: 1 a: 1}}"
        )
        self.marker = subprocess.Popen(
            [
                "ign",
                "service",
                "-s",
                "/marker",
                "--reqtype",
                "ignition.msgs.Marker",
                "--reptype",
                "ignition.msgs.Empty",
                "--timeout",
                "300",
                "--req",
                req,
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )


def main():
    rclpy.init()
    rclpy.spin(LaneNode())


if __name__ == "__main__":
    main()
