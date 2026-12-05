#!/usr/bin/python3
"""Scenario for the Gazebo closed loop: the gtest's lane and crossing runs,
and a speed-profile run (#13).

Waits until the car passes `start_x` at `start_speed` or more (the gtest
starts at x = 0), then publishes the reference and logs KPIs. Prints one
`KPI ...` line at the end and exits.

lane, crossing: for `duration` s, lane reference (y = 0 at 10 m/s) and the
obstacle prediction (ground-truth position, constant commanded velocity); drives
the obstacle (crossing: +1 m/s in y).

speed: straight road, no obstacle. The target speed follows a SpeedProfile
along the distance s driven since the run start (10 -> 6 -> 10 m/s by default,
all values are parameters). Ends at s = profile end + `settle` m. Reports the
mean speed of each hold over HOLD_WINDOW (before the NMPC's 2 s preview starts
braking or accelerating for the next ramp) and the commanded acceleration
(`cmd` topic).

curve (#14): the speed profile sampled along a Route: straight to the end of
the brake ramp, a 90 deg left arc over the whole slow hold (R = hold / (pi/2)),
straight on. Also reports lateral and heading error from TRACK_FROM m into
the run, and ref_psi_excess: the largest reference-yaw step beyond v dt / R.

curve_aware (#15): the same route, speed from its curvature (CurveAwareProfile):
v_high, capped at sqrt(a_lat R) on the arc, braking to reach the cap at the
arc entry and accelerating back from the exit. The #14 curve run is the
fixed-target baseline. Both curve runs report max_lat_acc (|vx r|) and run_time
(sim time to the end distance, the same for both).

curve_camera (#12): the curve route fixed at x0 = 0, painted as two labelled
lane lines LANE_WIDTH apart (spawned at node start, so the camera sees them
before the run). lane_node.py publishes the reference from the camera at the
constant `speed`; this node only scores it against the true route (no
reference, no green route line, which the camera would see).

`draw_route` (speed scenarios, GUI): at run start, spawn the route as a
visual-only green line on the road, and draw the driven path as a red line
(gz marker, updated every TRAIL_PERIOD ticks).

`log_file` (optional): CSV of t, s, x, y, v, v_ref, accel_cmd, lat_err, lat_acc
and v_cmd (cmd_adapter speed command, #21) per tick.
"""

import csv
import math
import random
import subprocess
from pathlib import Path

import rclpy
import yaml
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

from nmpc_driving_msgs.msg import (
    Circle,
    ObstaclePrediction,
    ObstaclePredictions,
    Reference,
    ReferencePoint,
)

V_REF = 10.0  # m/s, as test/scenario.hpp
HALF_WIDTH = 0.98  # m, Audibot body (collision mesh, #19)
OBSTACLE_R = 1.0  # m, model radius
KEEP_OUT = OBSTACLE_R + HALF_WIDTH + 0.3  # m, solver keep-out radius (0.3 m buffer)
CROSSING_VY = 1.0  # m/s
HOLD_WINDOW = (25.0, 10.0)  # m before a hold ends: the hold-speed average window
BEND = math.pi / 2  # rad, curve scenario: left bend over the whole slow hold
TRAIL_PERIOD, TRAIL_DS = (
    10,
    0.5,
)  # ticks between path-marker updates, m between path points
TRACK_FROM = 20.0  # m, curve: lateral/heading KPIs after the 0.5 m spawn offset settles
LANE_WIDTH, LANE_LINE = (
    3.5,
    0.15,
)  # m, curve_camera: lane width (line centres), line width
LANE_LABEL = 1  # segmentation label of the lane lines (lane_node `label`)


class ConstantProfile:
    """v everywhere, with the SpeedProfile attributes the KPIs read (no holds)."""

    def __init__(self, v: float):
        self.v_high = self.v_low = v
        self.s_brake = self.s_rise = math.inf

    def __call__(self, s: float) -> float:
        return self.v_high


class SpeedProfile:
    """Target speed over distance s: hold v_high for `hold` m, brake at
    `brake` m/s^2 to v_low, hold it for `hold` m, accelerate at `accel` m/s^2
    back to v_high and keep it. Ramps are constant acceleration in time,
    v(s) = sqrt(v0^2 + 2 a (s - s0))."""

    def __init__(self, v_high=10.0, v_low=6.0, accel=1.5, brake=2.0, hold=40.0):
        if not (0.0 < v_low < v_high and accel > 0.0 and brake > 0.0 and hold > 0.0):
            raise ValueError("need 0 < v_low < v_high and positive accel, brake, hold")
        self.v_high, self.v_low, self.accel, self.brake = v_high, v_low, accel, brake
        dv2 = v_high**2 - v_low**2
        self.s_brake = hold  # end of the v_high hold
        self.s_low = self.s_brake + dv2 / (2.0 * brake)
        self.s_rise = self.s_low + hold  # end of the v_low hold
        self.s_high = self.s_rise + dv2 / (2.0 * accel)

    def __call__(self, s: float) -> float:
        if s < self.s_brake:
            return self.v_high
        if s < self.s_low:
            return math.sqrt(self.v_high**2 - 2.0 * self.brake * (s - self.s_brake))
        if s < self.s_rise:
            return self.v_low
        if s < self.s_high:
            return math.sqrt(self.v_low**2 + 2.0 * self.accel * (s - self.s_rise))
        return self.v_high


class Route:
    """Straight-bend-straight route on arc length s from (x0, 0) heading +x:
    straight for l1 m, an arc of `radius` through `angle` rad (> 0 left,
    < 0 right), then straight on. l1 = inf is the straight road."""

    def __init__(
        self, x0: float, l1: float = math.inf, radius: float = 1.0, angle: float = 0.0
    ):
        self.x0, self.l1, self.radius, self.angle = x0, l1, radius, angle
        self.sign = 1.0 if angle >= 0.0 else -1.0
        self.s_exit = l1 + radius * abs(angle)
        self.exit = (
            x0 + l1 + radius * math.sin(abs(angle)),
            self.sign * radius * (1.0 - math.cos(angle)),
        )

    def pose(self, s: float) -> tuple:
        """(x, y, psi) at arc length s (s < 0 extends the first straight)."""
        if s <= self.l1:
            return self.x0 + s, 0.0, 0.0
        if s <= self.s_exit:
            phi = (s - self.l1) / self.radius
            return (
                self.x0 + self.l1 + self.radius * math.sin(phi),
                self.sign * self.radius * (1.0 - math.cos(phi)),
                self.sign * phi,
            )
        d = s - self.s_exit
        return (
            self.exit[0] + d * math.cos(self.angle),
            self.exit[1] + d * math.sin(self.angle),
            self.angle,
        )

    def project(self, x: float, y: float) -> tuple:
        """(s, lateral) of the nearest route point; lateral > 0 left of the route."""
        cands = [min(x - self.x0, self.l1)]
        if self.angle != 0.0 and math.isfinite(self.l1):
            dx, dy = x - self.x0 - self.l1, y - self.sign * self.radius  # from the arc centre
            phi = min(max(math.atan2(dx, -self.sign * dy), 0.0), abs(self.angle))
            cands.append(self.l1 + self.radius * phi)
            ex, ey = x - self.exit[0], y - self.exit[1]
            cands.append(
                self.s_exit
                + max(ex * math.cos(self.angle) + ey * math.sin(self.angle), 0.0)
            )

        def offset(s):
            px, py, psi = self.pose(s)
            return x - px, y - py, psi

        s = min(cands, key=lambda c: math.hypot(*offset(c)[:2]))
        dx, dy, psi = offset(s)
        return s, math.cos(psi) * dy - math.sin(psi) * dx


class CurveAwareProfile:
    """Target speed over a Route's arc length: v_high, capped at
    v_low = sqrt(a_lat R) on the arc. Brakes at `brake` m/s^2 to reach v_low at
    the arc entry, accelerates at `accel` m/s^2 from the exit (constant
    acceleration in time, as SpeedProfile). Same attributes as SpeedProfile:
    s_brake (ramp down starts), s_rise (arc exit, ramp up starts)."""

    def __init__(self, route: Route, v_high=10.0, a_lat=2.0, accel=1.5, brake=2.0):
        self.v_high, self.accel, self.brake, self.route = v_high, accel, brake, route
        self.v_low = math.sqrt(a_lat * route.radius)
        if not (0.0 < self.v_low < v_high and accel > 0.0 and brake > 0.0):
            raise ValueError(
                "need 0 < sqrt(a_lat R) < v_high and positive accel, brake"
            )
        self.s_brake = route.l1 - (v_high**2 - self.v_low**2) / (2.0 * brake)
        self.s_rise = route.s_exit

    def __call__(self, s: float) -> float:
        r = self.route
        if s < r.l1:
            return min(
                self.v_high, math.sqrt(self.v_low**2 + 2.0 * self.brake * (r.l1 - s))
            )
        if s <= r.s_exit:
            return self.v_low
        return min(
            self.v_high, math.sqrt(self.v_low**2 + 2.0 * self.accel * (s - r.s_exit))
        )


def profile_reference(profile, route: Route, s0: float, dt: float, n: int) -> list:
    """n + 1 points along the route from progress s0:
    v_k = profile(s_k), s_{k+1} = s_k + v_k dt, so arc length is the integral of v."""
    points, s = [], s0
    for _ in range(n + 1):
        v = profile(s)
        x, y, psi = route.pose(s)
        points.append(ReferencePoint(x=x, y=y, psi=psi, v=v))
        s += v * dt
    return points


def route_sdf(
    route: Route,
    length: float,
    ds: float = 1.0,
    offsets=(0.0,),
    start: float = 0.0,
    width: float = 0.12,
    rgb: str = "0 0.8 0",
    label=None,
    keep=lambda i, j: True,
) -> str:
    """Static, visual-only model: a thin strip every ds m along the route from
    arc length `start`, one per lateral offset (m, > 0 left), in the route's frame
    shifted to x0 = 0 (spawn the model at x0). `label`: segmentation label of
    every strip (Label system on the model). keep(i, j): draw strip i of offset j."""
    visuals = []
    for i in range(int(start / ds), int(length / ds)):
        x, y, psi = route.pose((i + 0.5) * ds)
        for j, o in enumerate(offsets):
            if not keep(i, j):
                continue
            visuals.append(
                f'<visual name="v{i}_{j}"><pose>{x - route.x0 - o * math.sin(psi)} '
                f"{y + o * math.cos(psi)} 0.01 0 0 {psi}</pose>"
                f"<geometry><box><size>{ds} {width} 0.01</size></box></geometry>"
                f"<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual>"
            )
    plugin = (
        '<plugin filename="ignition-gazebo-label-system" name="ignition::gazebo::systems::Label">'
        f"<label>{label}</label></plugin>"
        if label is not None
        else ""
    )
    return (
        '<sdf version="1.8"><model name="route"><static>true</static><link name="link">'
        + "".join(visuals)
        + "</link>"
        + plugin
        + "</model></sdf>"
    )


def spawn(sdf: str, x: float) -> None:
    """Fire and forget: a failed spawn only loses the drawing."""
    subprocess.Popen(
        [
            "ros2",
            "run",
            "ros_gz_sim",
            "create",
            "-world",
            "road",
            "-name",
            "route",
            "-string",
            sdf,
            "-x",
            str(x),
        ],
        stdout=subprocess.DEVNULL,
    )


def yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


class Scenario(Node):
    def __init__(self):
        super().__init__("scenario_node")
        self.scenario = self.declare_parameter("scenario", "lane").value
        if self.scenario not in (
            "lane",
            "crossing",
            "speed",
            "curve",
            "curve_aware",
            "curve_camera",
        ):
            raise ValueError(f"unknown scenario {self.scenario}")
        self.crossing = self.scenario == "crossing"
        self.camera = self.scenario == "curve_camera"
        self.curve = self.scenario in ("curve", "curve_aware", "curve_camera")
        self.speed = self.scenario in ("speed", "curve", "curve_aware", "curve_camera")
        p = lambda name, default: self.declare_parameter(name, default).value
        self.profile = SpeedProfile(
            p("v_high", 10.0),
            p("v_low", 6.0),
            p("accel", 1.5),
            p("brake", 2.0),
            p("hold", 40.0),
        )
        self.a_lat = p("a_lat", 2.0)
        self.target = (
            self.profile
        )  # curve_aware: replaced at run start (needs the route)
        self.end_s = self.profile.s_high + p(
            "settle", 25.0
        )  # route-based, same for both curve runs
        log_file = p("log_file", "")
        self.draw_route = p("draw_route", False)
        self.trail, self.trail_proc, self.ticks = [], None, 0
        self.duration = self.declare_parameter("duration", 8.0).value
        self.start_speed = self.declare_parameter("start_speed", 9.9).value
        self.start_x = self.declare_parameter("start_x", 0.0).value
        share = Path(get_package_share_directory("nmpc_driving"))
        mpc = yaml.safe_load((share / "config" / "vehicle.yaml").read_text())["mpc"]
        self.dt, self.horizon = mpc["dt"], mpc["horizon"]

        self.car = self.obs = self.sim_time = None
        self.t0 = None  # (wall, sim) at run start
        self.ox0 = None
        self.route = None
        if self.camera:  # fixed route, lane lines up before the car gets there
            pr = self.profile
            self.target = ConstantProfile(p("speed", 8.0))
            radius = p("radius", (pr.s_rise - pr.s_low) / BEND)
            self.route = Route(0.0, pr.s_low, radius, math.radians(p("bend_deg", 90.0)))
            half = LANE_WIDTH / 2.0
            lines = p("lines", "solid")
            worn = random.Random(LANE_LABEL).random  # same wear every run
            keep, rgb = {
                "solid": (lambda i, j: True, "1 1 1"),
                "dashed": (lambda i, j: i % 6 < 3, "1 1 1"),  # 3 m on, 3 m off
                "worn": (lambda i, j: worn() > 0.25, "0.65 0.65 0.65"),
            }[lines]
            spawn(
                route_sdf(
                    self.route,
                    self.end_s + 30.0,
                    offsets=(half, -half),
                    start=-30.0,
                    width=LANE_LINE,
                    rgb=rgb,
                    label=LANE_LABEL,
                    keep=keep,
                ),
                0.0,
            )
        self.accel_cmd = self.v_cmd = math.nan
        self.kpi = dict(
            clearance=math.inf,
            lat_err=[],
            lat_acc=[],
            jerk=[],
            accel=[],
            v_err=[],
            hold_high=[],
            hold_low=[],
            heading_err=[],
            psi_excess=[],
            departures=0,  # wheel over a lane line (#25)
            time_out=0.0,
        )
        self.outside = (False, None)  # (last sample outside, its sim time)
        self.log = None
        if log_file:
            self.log_fh = open(log_file, "w", newline="")
            self.log = csv.writer(self.log_fh)
            self.log.writerow(
                [
                    "t",
                    "s",
                    "x",
                    "y",
                    "v",
                    "v_ref",
                    "accel_cmd",
                    "lat_err",
                    "lat_acc",
                    "v_cmd",
                ]
            )
        self.prev_ay = None

        self.create_subscription(
            Odometry, "odom", lambda m: setattr(self, "car", m), 10
        )
        self.create_subscription(
            Odometry, "obstacle/odom", lambda m: setattr(self, "obs", m), 10
        )
        self.create_subscription(
            AckermannDriveStamped,
            "cmd",
            lambda m: setattr(self, "accel_cmd", m.drive.acceleration),
            10,
        )
        self.create_subscription(
            Twist, "cmd_vel", lambda m: setattr(self, "v_cmd", m.linear.x), 10
        )
        self.create_subscription(
            Clock,
            "/clock",
            lambda m: setattr(self, "sim_time", m.clock.sec + 1e-9 * m.clock.nanosec),
            10,
        )
        self.ref_pub = self.create_publisher(Reference, "reference", 1)
        self.obs_pub = self.create_publisher(ObstaclePredictions, "obstacles", 1)
        self.obs_vel_pub = self.create_publisher(Twist, "obstacle/cmd_vel", 1)
        self.create_timer(self.dt, self.tick)
        self.done = False

    def tick(self):
        if (
            self.car is None
            or self.sim_time is None
            or (self.obs is None and not self.speed)
        ):
            return
        p, tw = self.car.pose.pose, self.car.twist.twist
        x, y, vx, r = p.position.x, p.position.y, tw.linear.x, tw.angular.z
        if self.t0 is None:
            if vx < self.start_speed or x < self.start_x:
                return
            self.t0 = (self.get_clock().now().nanoseconds * 1e-9, self.sim_time)
            pr = self.profile
            if not self.camera:
                self.route = (
                    Route(x, pr.s_low, (pr.s_rise - pr.s_low) / BEND, BEND)
                    if self.curve
                    else Route(x)
                )
                if self.draw_route:
                    spawn(route_sdf(self.route, self.end_s + 10.0), self.route.x0)
            if self.scenario == "curve_aware":
                self.target = CurveAwareProfile(
                    self.route, pr.v_high, self.a_lat, pr.accel, pr.brake
                )
            if not self.speed:
                self.ox0 = self.obs.pose.pose.position.x
            self.get_logger().info(
                f"run start at x = {x:.2f} m, y = {y:.2f} m, v = {vx:.2f} m/s"
            )

        ref = Reference()
        ref.header.stamp = self.car.header.stamp  # nmpc_node shifts by its age (#21)
        k = self.kpi
        wall = self.get_clock().now().nanoseconds * 1e-9 - self.t0[0]
        if self.speed:
            s, lat = self.route.project(x, y)
            if not self.camera:  # curve_camera: lane_node.py publishes it
                ref.points = profile_reference(
                    self.target, self.route, s, self.dt, self.horizon
                )
            ay = vx * r  # steady-state lateral acceleration, body frame
            k["lat_acc"].append(abs(ay))
            if self.curve:
                pts = ref.points
                # reference yaw must not jump: per-sample change <= arc turn v dt / R
                if pts:
                    k["psi_excess"].append(
                        max(
                            abs(b.psi - a.psi) - a.v * self.dt / self.route.radius
                            for a, b in zip(pts, pts[1:])
                        )
                    )
                if s >= TRACK_FROM:
                    k["lat_err"].append(lat)
                    # departure (#25): a wheel past a line centre, |lat| > 3.5/2 - 0.98 m
                    out = abs(lat) > LANE_WIDTH / 2 - HALF_WIDTH
                    was, t_prev = self.outside
                    k["departures"] += out and not was
                    if out and t_prev is not None:
                        k["time_out"] += self.sim_time - t_prev
                    self.outside = (out, self.sim_time)
                    err = yaw(p.orientation) - self.route.pose(s)[2]
                    k["heading_err"].append(
                        abs(math.atan2(math.sin(err), math.cos(err)))
                    )
            if not self.camera:
                self.ref_pub.publish(ref)
            if self.draw_route:
                self.draw_trail(x, y)
            v_ref = self.target(s)
            k["v_err"].append(vx - v_ref)
            if not math.isnan(self.accel_cmd):
                k["accel"].append(self.accel_cmd)
            for key, s_end in (
                ("hold_high", self.target.s_brake),
                ("hold_low", self.target.s_rise),
            ):
                if s_end - HOLD_WINDOW[0] <= s < s_end - HOLD_WINDOW[1]:
                    k[key].append(vx)
            if self.log:
                self.log.writerow(
                    [
                        f"{wall:.3f}",
                        f"{s:.3f}",
                        f"{x:.3f}",
                        f"{y:.3f}",
                        f"{vx:.3f}",
                        f"{v_ref:.3f}",
                        f"{self.accel_cmd:.3f}",
                        f"{lat:.3f}",
                        f"{ay:.3f}",
                        f"{self.v_cmd:.3f}",
                    ]
                )
            if s >= self.end_s:
                self.report(vx, wall)
            return

        vy_obs = CROSSING_VY if self.crossing else 0.0
        self.obs_vel_pub.publish(Twist(linear=Vector3(y=vy_obs)))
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
        obs.header.stamp = self.obs.header.stamp  # nmpc_node shifts by its age (#23)
        self.obs_pub.publish(obs)

        k["clearance"] = min(
            k["clearance"], math.hypot(x - ox, y - oy) - OBSTACLE_R - HALF_WIDTH
        )
        ay = vx * r  # steady-state lateral acceleration, body frame
        k["lat_acc"].append(abs(ay))
        if self.prev_ay is not None:
            k["jerk"].append(abs(ay - self.prev_ay) / self.dt)
        self.prev_ay = ay
        if x > self.ox0 + 25.0:
            k["lat_err"].append(y)

        if wall >= self.duration:
            self.report(vx, wall)

    def draw_trail(self, x, y):
        """Red line strip through the driven positions; skips an update while the previous one runs."""
        if (
            not self.trail
            or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) >= TRAIL_DS
        ):
            self.trail.append((x, y))
        self.ticks += 1
        if self.ticks % TRAIL_PERIOD or len(self.trail) < 2:
            return
        if self.trail_proc is not None and self.trail_proc.poll() is None:
            return
        pts = " ".join(
            f"point {{x: {px:.2f} y: {py:.2f} z: 0.03}}" for px, py in self.trail
        )
        req = (
            'ns: "path" id: 1 action: ADD_MODIFY type: LINE_STRIP '
            + pts
            + " material {ambient {r: 1 a: 1} diffuse {r: 1 a: 1} emissive {r: 1 a: 1}}"
        )
        self.trail_proc = subprocess.Popen(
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

    def report(self, vx, wall):
        k = self.kpi
        rtf = (self.sim_time - self.t0[1]) / wall
        if self.log:
            self.log_fh.close()
        if self.speed:
            err = k["v_err"]
            mean = lambda xs: sum(xs) / len(xs) if xs else math.nan
            curve = ""
            if self.curve:
                lat = k["lat_err"]
                curve = (
                    f"lateral_rms={math.sqrt(mean([e * e for e in lat])):.3f} "
                    f"lateral_max={max(map(abs, lat), default=math.nan):.3f} "
                    f"heading_err_max={max(k['heading_err'], default=math.nan):.4f} "
                    f"departures={k['departures']} time_out={k['time_out']:.2f} "
                    f"ref_psi_excess={max(k['psi_excess'], default=math.nan):.2e} "
                    f"max_lat_acc={max(k['lat_acc']):.3f} "
                    f"run_time={self.sim_time - self.t0[1]:.2f} "
                )
            self.get_logger().info(
                f"KPI scenario={self.scenario} {curve}hold_high_speed={mean(k['hold_high']):.3f} "
                f"hold_low_speed={mean(k['hold_low']):.3f} final_speed={vx:.3f} "
                f"v_high={self.target.v_high:.3f} v_low={self.target.v_low:.3f} "
                f"speed_err_rms={math.sqrt(sum(e * e for e in err) / len(err)):.3f} "
                f"speed_err_max={max(abs(e) for e in err):.3f} "
                f"accel_cmd_min={min(k['accel'], default=math.nan):.3f} "
                f"accel_cmd_max={max(k['accel'], default=math.nan):.3f} rtf={rtf:.3f}"
            )
            self.done = True
            return
        rms = (
            math.sqrt(sum(e * e for e in k["lat_err"]) / len(k["lat_err"]))
            if k["lat_err"]
            else math.nan
        )
        jerk = sorted(k["jerk"])
        p95 = jerk[int(0.95 * (len(jerk) - 1))] if jerk else math.nan
        self.get_logger().info(
            f"KPI scenario={self.scenario} "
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
