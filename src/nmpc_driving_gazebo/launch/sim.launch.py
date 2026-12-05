"""Closed-loop NMPC in Gazebo Fortress (#10).

ros2 launch nmpc_driving_gazebo sim.launch.py scenario:=lane|crossing|speed|curve|curve_aware|step_steer gui:=true|false [log_file:=path.csv]
  speed profile (#13, also curve #14): [v_high:=10.0 v_low:=6.0 accel:=1.5 brake:=2.0 hold:=40.0]
  curve_aware (#15): same route as curve, [a_lat:=2.0] lateral acceleration budget, m/s^2
  step_steer (#19): no NMPC, step_steer.py drives cmd_vel and fits the cornering stiffness

Spawns the Audibot car (models/audibot, steering limit from
nmpc_driving/config/vehicle.yaml) at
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
OBSTACLE_START = {"lane": (40.0, 0.0), "crossing": (40.0, -4.0), "speed": None, "curve": None, "curve_aware": None, "step_steer": None}
SPAWN_Z = 0.02  # m, model origin at ground height (wheel bottoms at 0.001 m)


def render_car(cfg: dict) -> str:
    steer = cfg["limits"]["steer"]
    model = Path(get_package_share_directory("nmpc_driving_gazebo"), "models", "audibot")
    return Template((model / "model.sdf.in").read_text()).substitute(
        meshes=model / "meshes", steer=steer, plugin_steering_limit=math.asin(math.tan(steer)))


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
                   "-x", str(CAR_START[0]), "-y", str(CAR_START[1]), "-z", str(SPAWN_Z)],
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
    if scenario == "step_steer":  # step_steer.py is the only cmd_vel publisher
        scenario_node = Node(package="nmpc_driving_gazebo", executable="step_steer.py", output="screen",
                             parameters=[{"log_file": log_file}])
        actions = [partition, gz, spawn_car, bridge, scenario_node]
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
        DeclareLaunchArgument("scenario", default_value="lane", description="lane | crossing | speed | curve | curve_aware | step_steer"),
        DeclareLaunchArgument("log_file", default_value="", description="speed: CSV log of v, v_ref, accel_cmd"),
        DeclareLaunchArgument("gui", default_value="true", description="show the Gazebo GUI"),
        *[DeclareLaunchArgument(k, default_value=v, description="speed profile") for k, v in PROFILE_ARGS.items()],
        OpaqueFunction(function=setup),
    ])
