"""Closed-loop NMPC in Gazebo Fortress (#10).

ros2 launch nmpc_driving_gazebo sim.launch.py scenario:=lane|crossing|speed|curve|curve_aware gui:=true|false [log_file:=path.csv]
  speed profile (#13, also curve #14): [v_high:=10.0 v_low:=6.0 accel:=1.5 brake:=2.0 hold:=40.0]
  curve_aware (#15): same route as curve, [a_lat:=2.0] lateral acceleration budget, m/s^2

Renders the car from nmpc_driving/config/vehicle.yaml, spawns it at
(-17, 0.5) (it reaches 10 m/s near x = 0) and the obstacle at (40, 0) or
(40, -4) (speed #13 and curve #14 scenarios: no obstacle), and starts the bridge, nmpc_node, cmd_adapter and scenario_node.
The launch shuts down when the scenario ends. With the GUI, the camera follows
the car and speed scenarios draw the route (green line).
"""

import math
import os
from pathlib import Path
from string import Template

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAR_START = (-17.0, 0.5)
# speed scenario (#13): m/s, m/s, m/s^2, m/s^2 (magnitude), m per hold
PROFILE_ARGS = {"v_high": "10.0", "v_low": "6.0", "accel": "1.5", "brake": "2.0", "hold": "40.0", "a_lat": "2.0"}
OBSTACLE_START = {"lane": (40.0, 0.0), "crossing": (40.0, -4.0), "speed": None, "curve": None, "curve_aware": None}
WHEEL_RADIUS, WHEEL_WIDTH, WHEEL_MASS = 0.3, 0.2, 20.0
TRACK = 1.6  # m

WHEEL = """
    <link name="{name}">
      <pose>{x} {y} 0 -1.5707963 0 0</pose>
      <inertial><mass>{m}</mass><inertia><ixx>{ixx}</ixx><iyy>{ixx}</iyy><izz>{izz}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
      <collision name="collision">
        <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><cylinder><radius>{r}</radius><length>{w}</length></cylinder></geometry>
        <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
      </visual>
    </link>"""


def render_car(cfg: dict) -> str:
    veh, lim = cfg["vehicle"], cfg["limits"]
    lf, lr, ht = veh["lf"], veh["lr"], TRACK / 2
    corners = {
        "front_left_wheel": (lf, ht),
        "front_right_wheel": (lf, -ht),
        "rear_left_wheel": (-lr, ht),
        "rear_right_wheel": (-lr, -ht),
    }
    wheel_ixx = WHEEL_MASS * (3 * WHEEL_RADIUS**2 + WHEEL_WIDTH**2) / 12
    wheels = "".join(
        WHEEL.format(name=n, x=x, y=y, m=WHEEL_MASS, ixx=wheel_ixx,
                     izz=WHEEL_MASS * WHEEL_RADIUS**2 / 2, r=WHEEL_RADIUS, w=WHEEL_WIDTH)
        for n, (x, y) in corners.items()
    )
    # chassis gets the rest of the mass and yaw inertia (2 kg of steering links)
    m = veh["mass"] - 4 * WHEEL_MASS - 2.0
    izz = veh["yaw_inertia"] - sum(WHEEL_MASS * (x * x + y * y) for x, y in corners.values())
    body = lf + lr + 1.6
    template = Path(get_package_share_directory("nmpc_driving_gazebo"), "models", "car.sdf.in")
    return Template(template.read_text()).substitute(
        chassis_mass=m,
        chassis_ixx=m * (1.8**2 + 1.0**2) / 12,
        chassis_iyy=m * (body**2 + 1.0**2) / 12,
        chassis_izz=izz,
        body_length=body,
        lf=lf,
        half_track=ht,
        track=TRACK,
        wheels=wheels,
        steer=lim["steer"],
        plugin_steering_limit=math.asin(math.tan(lim["steer"])),
        wheel_base=lf + lr,
        wheel_radius=WHEEL_RADIUS,
    )


def setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    if scenario not in OBSTACLE_START:
        raise ValueError(f"scenario must be one of {list(OBSTACLE_START)}")
    share = Path(get_package_share_directory("nmpc_driving_gazebo"))
    cfg = yaml.safe_load(
        Path(get_package_share_directory("nmpc_driving"), "config", "vehicle.yaml").read_text()
    )
    world = share / "worlds" / "road.sdf"
    log_file = LaunchConfiguration("log_file").perform(context)
    profile = {k: float(LaunchConfiguration(k).perform(context)) for k in PROFILE_ARGS}

    # Own gz-transport partition per launch: a leftover server from another run
    # cannot publish into this one. ign is started without a shell (unlike
    # ros_gz_sim's gz_sim.launch.py), so shutdown reaches the server.
    partition = SetEnvironmentVariable("IGN_PARTITION", f"nmpc_driving_{os.getpid()}")
    gz = ExecuteProcess(
        cmd=["ign", "gazebo", "-r", *([] if gui else ["-s"]), str(world)],
        output="screen", sigterm_timeout="5", sigkill_timeout="5",
    )
    spawn_car = Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=["-world", "road", "-name", "car", "-string", render_car(cfg),
                   "-x", str(CAR_START[0]), "-y", str(CAR_START[1]), "-z", str(WHEEL_RADIUS + 0.02)],
    )
    spawn_obstacle = []
    if OBSTACLE_START[scenario] is not None:
        ox, oy = OBSTACLE_START[scenario]
        spawn_obstacle = [Node(
            package="ros_gz_sim", executable="create", output="screen",
            arguments=["-world", "road", "-name", "obstacle", "-file", str(share / "models" / "obstacle.sdf"),
                       "-x", str(ox), "-y", str(oy), "-z", "0.76"],
        )]
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=[
            "/model/car/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/model/car/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/world/road/model/car/joint_state@sensor_msgs/msg/JointState[ignition.msgs.Model",
            "/model/obstacle/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/model/obstacle/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
        ],
        remappings=[
            ("/model/car/odometry", "/odom"),
            ("/model/car/cmd_vel", "/cmd_vel"),
            ("/world/road/model/car/joint_state", "/joint_states"),
            ("/model/obstacle/odometry", "/obstacle/odom"),
            ("/model/obstacle/cmd_vel", "/obstacle/cmd_vel"),
        ],
    )
    nmpc = Node(package="nmpc_driving", executable="nmpc_node", output="screen")
    adapter = Node(package="nmpc_driving_gazebo", executable="cmd_adapter.py", output="screen")
    scenario_node = Node(
        package="nmpc_driving_gazebo", executable="scenario_node.py", output="screen",
        parameters=[{"scenario": scenario, "log_file": log_file, "draw_route": gui, **profile}],
    )
    actions = [partition, gz, spawn_car, *spawn_obstacle, bridge, nmpc, adapter, scenario_node]
    actions.append(RegisterEventHandler(OnProcessExit(
        target_action=scenario_node, on_exit=[EmitEvent(event=Shutdown(reason="scenario done"))])))
    if gui:
        # camera behind and above the car (CameraTracking GUI plugin); the GUI needs a moment after the spawn
        service = lambda name, typ, req: ExecuteProcess(cmd=[  # noqa: E731
            "ign", "service", "-s", name, "--reqtype", typ, "--reptype", "ignition.msgs.Boolean",
            "--timeout", "3000", "--req", req], output="screen")
        actions.append(RegisterEventHandler(OnProcessExit(target_action=spawn_car, on_exit=[TimerAction(
            period=2.0, actions=[service("/gui/follow/offset", "ignition.msgs.Vector3d", "x: -12, y: 0, z: 5"),
                                 service("/gui/follow", "ignition.msgs.StringMsg", 'data: "car"')])])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="lane", description="lane | crossing | speed | curve | curve_aware"),
        DeclareLaunchArgument("log_file", default_value="", description="speed: CSV log of v, v_ref, accel_cmd"),
        DeclareLaunchArgument("gui", default_value="true", description="show the Gazebo GUI"),
        *[DeclareLaunchArgument(k, default_value=v, description="speed profile") for k, v in PROFILE_ARGS.items()],
        OpaqueFunction(function=setup),
    ])
