"""Closed-loop NMPC in Gazebo Fortress (#10).

ros2 launch nmpc_driving_gazebo sim.launch.py scenario:=lane|crossing|speed|curve|curve_aware|curve_camera|step_steer gui:=true|false [log_file:=path.csv]
  speed profile (#13, also curve #14): [v_high:=10.0 v_low:=6.0 accel:=1.5 brake:=2.0 hold:=40.0]
  curve_aware (#15): same route as curve, [a_lat:=2.0] lateral acceleration budget, m/s^2
  curve_camera (#12): curve route painted as lane lines, reference from the car's
    front camera (ground-truth segmentation -> lane_node.py), [speed:=8.0] m/s
    (>= ~4: RK4 stability floor, generate_solver.py);
    the GUI shows the camera and the segmentation, lane_node draws its path (yellow)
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
import re
import tempfile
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
PROFILE_ARGS = {
    "v_high": "10.0",
    "v_low": "6.0",
    "accel": "1.5",
    "brake": "2.0",
    "hold": "40.0",
    "a_lat": "2.0",
    "speed": "8.0",
    # curve_camera route (#25): bend radius (m) and signed angle (deg, < 0 right)
    "radius": str((80.0 - 40.0) / (math.pi / 2)),  # the curve scenario's R
    "bend_deg": "90.0",
}
# curve_camera paint and road (#25): lines solid | dashed | worn, road colour "r g b"
# collection: lateral perturbation amplitude (m) and its seed, dataset dir ("" = off)
CAMERA_ARGS = {"lines": "solid", "road_rgb": "0.3 0.3 0.3", "perturb": "0.0", "seed": "0", "record_dir": ""}
OBSTACLE_START = {
    "lane": (40.0, 0.0),
    "crossing": (40.0, -4.0),
    "speed": None,
    "curve": None,
    "curve_aware": None,
    "curve_camera": None,
    "step_steer": None,
}
SPAWN_Z = 0.02  # m, model origin at ground height (wheel bottoms at 0.001 m)
# curve_camera front camera (#12): car frame x (m, from the CG origin), height above
# ground (m), pitch down (rad, 10 deg), horizontal FOV (rad), image size, rate (Hz)
CAMERA = {
    "cam_x": 0.3,
    "cam_h": 1.3,
    "cam_pitch": 0.1745,
    "hfov": 1.5708,
    "width": 640,
    "height": 360,
    "rate": 20,
}
CHASSIS = (-1.368, 0.36)  # chassis link x, z in the car model (models/audibot)


def camera_sensors(c: dict, seg: bool = True) -> str:
    """RGB and (seg) ground-truth segmentation cameras, co-located, same intrinsics."""
    pose = f"{c['cam_x'] - CHASSIS[0]} 0 {c['cam_h'] - SPAWN_Z - CHASSIS[1]} 0 {c['cam_pitch']} 0"
    cam = (
        f"<horizontal_fov>{c['hfov']}</horizontal_fov><image><width>{c['width']}</width>"
        f"<height>{c['height']}</height></image><clip><near>0.1</near><far>100</far></clip>"
    )
    tail = f"<always_on>1</always_on><update_rate>{c['rate']}</update_rate></sensor>"
    return (
        f'<sensor name="front_camera" type="camera"><pose>{pose}</pose><topic>front_camera</topic>'
        f"<camera>{cam}</camera>{tail}"
        + (
            f'<sensor name="lane_seg" type="segmentation"><pose>{pose}</pose><topic>lane_seg</topic>'
            f"<camera><segmentation_type>semantic</segmentation_type>{cam}</camera>{tail}"
            if seg
            else ""
        )
    )


def render_car(cfg: dict, camera: bool = False, seg: bool = True) -> str:
    steer = cfg["limits"]["steer"]
    model = Path(
        get_package_share_directory("nmpc_driving_gazebo"), "models", "audibot"
    )
    return Template((model / "model.sdf.in").read_text()).substitute(
        meshes=model / "meshes",
        steer=steer,
        plugin_steering_limit=math.asin(math.tan(steer)),
        camera_sensors=camera_sensors(CAMERA, seg) if camera else "",
        camera_system='<plugin filename="ignition-gazebo-sensors-system" name="gz::sim::systems::Sensors">'
        "<render_engine>ogre2</render_engine></plugin>"
        if camera
        else "",
    )


def setup(context):
    scenario = LaunchConfiguration("scenario").perform(context)
    gui = LaunchConfiguration("gui").perform(context).lower() == "true"
    if scenario not in OBSTACLE_START:
        raise ValueError(f"scenario must be one of {list(OBSTACLE_START)}")
    share = Path(get_package_share_directory("nmpc_driving_gazebo"))
    cfg = yaml.safe_load(
        Path(
            get_package_share_directory("nmpc_driving"), "config", "vehicle.yaml"
        ).read_text()
    )
    world = share / "worlds" / "road.sdf"
    looks = {k: LaunchConfiguration(k).perform(context) for k in CAMERA_ARGS}
    log_file = LaunchConfiguration("log_file").perform(context)
    profile = {k: float(LaunchConfiguration(k).perform(context)) for k in PROFILE_ARGS}
    camera = scenario == "curve_camera"
    # mask:=learned (#25): no segmentation sensor at all, an external model
    # publishes lane_mask from front_camera; ground truth only scores the run
    mask = LaunchConfiguration("mask").perform(context)
    if mask not in ("gt", "learned"):
        raise ValueError("mask must be gt or learned")
    seg = mask == "gt"
    if camera:  # no unlabelled centre line under the camera; road colour (#25)
        text = re.sub(r'\s*<visual name="centre_line">.*?</visual>', "", world.read_text(), flags=re.DOTALL)
        rgb = looks["road_rgb"]
        text = text.replace(
            "<ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material><!-- road -->",
            f"<ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material>",
        )
        world = Path(tempfile.mkdtemp(prefix="nmpc_world_")) / "road.sdf"
        world.write_text(text)

    # Own gz-transport partition per launch: a leftover server from another run
    # cannot publish into this one. ign is started without a shell (unlike
    # ros_gz_sim's gz_sim.launch.py), so shutdown reaches the server.
    partition = SetEnvironmentVariable("IGN_PARTITION", f"nmpc_driving_{os.getpid()}")
    gz = ExecuteProcess(
        cmd=[
            "ign",
            "gazebo",
            "-r",
            *([] if gui else ["-s", "--headless-rendering"] if camera else ["-s"]),
            *(
                ["--gui-config", str(share / "config" / "gui.config")]
                if gui and camera
                else []
            ),
            str(world),
        ],
        output="screen",
        sigterm_timeout="5",
        sigkill_timeout="5",
    )
    spawn_car = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world",
            "road",
            "-name",
            "car",
            "-string",
            render_car(cfg, camera, seg),
            "-x",
            str(CAR_START[0]),
            "-y",
            str(CAR_START[1]),
            "-z",
            str(SPAWN_Z),
        ],
    )
    spawn_obstacle = []
    if OBSTACLE_START[scenario] is not None:
        ox, oy = OBSTACLE_START[scenario]
        spawn_obstacle = [
            Node(
                package="ros_gz_sim",
                executable="create",
                output="screen",
                arguments=[
                    "-world",
                    "road",
                    "-name",
                    "obstacle",
                    "-file",
                    str(share / "models" / "obstacle.sdf"),
                    "-x",
                    str(ox),
                    "-y",
                    str(oy),
                    "-z",
                    "0.76",
                ],
            )
        ]
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        arguments=[
            "/model/car/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/model/car/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/world/road/model/car/joint_state@sensor_msgs/msg/JointState[ignition.msgs.Model",
            "/model/obstacle/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry",
            "/model/obstacle/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
            "/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
            *(["/front_camera@sensor_msgs/msg/Image[ignition.msgs.Image"] if camera else []),
            *(
                ["/lane_seg/labels_map@sensor_msgs/msg/Image[ignition.msgs.Image"]
                if camera and seg
                else []
            ),
        ],
        remappings=[
            ("/model/car/odometry", "/odom"),
            ("/model/car/cmd_vel", "/cmd_vel"),
            ("/world/road/model/car/joint_state", "/joint_states"),
            ("/model/obstacle/odometry", "/obstacle/odom"),
            ("/model/obstacle/cmd_vel", "/obstacle/cmd_vel"),
            (
                "/lane_seg/labels_map",
                "/lane_mask",
            ),  # ground truth feeds the generic mask topic
        ],
    )
    nmpc = Node(
        package="nmpc_driving",
        executable="nmpc_node",
        output="screen",
        parameters=[{"log_ticks": LaunchConfiguration("log_ticks").perform(context) == "true"}],
    )
    adapter = Node(
        package="nmpc_driving_gazebo", executable="cmd_adapter.py", output="screen"
    )
    scenario_node = Node(
        package="nmpc_driving_gazebo",
        executable="scenario_node.py",
        output="screen",
        parameters=[
            {
                "scenario": scenario,
                "log_file": log_file,
                "draw_route": gui,
                **profile,
                **({"start_speed": 0.0, "lines": looks["lines"]} if camera else {}),
            }
        ],  # camera: any speed
    )
    actions = [
        partition,
        gz,
        spawn_car,
        *spawn_obstacle,
        bridge,
        nmpc,
        adapter,
        scenario_node,
    ]
    if camera:
        actions.append(
            Node(
                package="nmpc_driving_gazebo",
                executable="lane_node.py",
                output="screen",
                parameters=[
                    {
                        **{k: v for k, v in CAMERA.items() if k != "rate"},
                        "speed": profile["speed"],
                        "draw": gui,
                        "perturb": float(looks["perturb"]),
                        "seed": int(looks["seed"]),
                        "use_sim_time": True,  # latency vs the sim-time image stamp (#25)
                    }
                ],
            )
        )
        if looks["record_dir"]:  # dataset collection (#25)
            actions.append(Node(package="nmpc_driving_gazebo", executable="record_node.py", output="screen",
                                parameters=[{"out_dir": looks["record_dir"]}]))
    if scenario == "step_steer":  # step_steer.py is the only cmd_vel publisher
        scenario_node = Node(
            package="nmpc_driving_gazebo",
            executable="step_steer.py",
            output="screen",
            parameters=[{"log_file": log_file}],
        )
        actions = [partition, gz, spawn_car, bridge, scenario_node]
    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=scenario_node,
                on_exit=[EmitEvent(event=Shutdown(reason="scenario done"))],
            )
        )
    )
    if gui:
        # camera behind and above the car (CameraTracking GUI plugin); the GUI needs a moment after the spawn
        service = lambda name, typ, req: ExecuteProcess(
            cmd=[
                "ign",
                "service",
                "-s",
                name,
                "--reqtype",
                typ,
                "--reptype",
                "ignition.msgs.Boolean",
                "--timeout",
                "3000",
                "--req",
                req,
            ],
            output="screen",
        )
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_car,
                    # again at 8 s: with the cameras the GUI loads slower, and a follow
                    # request sent before the car is in its scene is dropped (#12)
                    on_exit=[
                        TimerAction(
                            period=period,
                            actions=[
                                service(
                                    "/gui/follow/offset",
                                    "ignition.msgs.Vector3d",
                                    "x: -12, y: 0, z: 5",
                                ),
                                service(
                                    "/gui/follow",
                                    "ignition.msgs.StringMsg",
                                    'data: "car"',
                                ),
                            ],
                        )
                        for period in (2.0, 8.0)
                    ],
                )
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "scenario",
                default_value="lane",
                description="lane | crossing | speed | curve | curve_aware | curve_camera | step_steer",
            ),
            DeclareLaunchArgument(
                "log_file",
                default_value="",
                description="speed: CSV log of v, v_ref, accel_cmd",
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", description="show the Gazebo GUI"
            ),
            DeclareLaunchArgument(
                "log_ticks", default_value="false", description="nmpc_node: one TICK line per solve (#23)"
            ),
            *[
                DeclareLaunchArgument(k, default_value=v, description="curve_camera look")
                for k, v in CAMERA_ARGS.items()
            ],
            DeclareLaunchArgument(
                "mask",
                default_value="gt",
                description="curve_camera lane_mask source: gt (segmentation camera) | learned (external node, #25)",
            ),
            *[
                DeclareLaunchArgument(k, default_value=v, description="speed profile")
                for k, v in PROFILE_ARGS.items()
            ],
            OpaqueFunction(function=setup),
        ]
    )
