"""Learned lane mask (#25): ground truth is never a run-time input.

curve_camera with mask:=learned must have no segmentation sensor and nothing on
the ROS graph publishing or subscribing to a lane_seg topic, while front_camera
(the learned model's input) is bridged. The inference node itself (vision/infer.py,
run outside this launch) must subscribe to front_camera only.
"""

import re
import time
import unittest
from pathlib import Path

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

WATCH = 10.0  # s of graph observation after startup
INFER = Path(__file__).resolve().parents[3] / "vision" / "infer.py"


@pytest.mark.launch_test
def generate_test_description():
    sim = Path(
        get_package_share_directory("nmpc_driving_gazebo"), "launch", "sim.launch.py"
    )
    return launch.LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(sim)),
                launch_arguments={
                    "scenario": "curve_camera",
                    "gui": "false",
                    "mask": "learned",
                }.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestLearnedMask(unittest.TestCase):
    def test_no_ground_truth_topic(self):
        rclpy.init()
        node = rclpy.create_node("probe")
        seen, camera = set(), False
        try:
            end = time.monotonic() + WATCH
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
                for name, _ in node.get_topic_names_and_types():
                    camera |= (
                        name == "/front_camera" and node.count_publishers(name) > 0
                    )
                    if "lane_seg" in name and (
                        node.count_publishers(name) or node.count_subscribers(name)
                    ):
                        seen.add(name)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        self.assertTrue(camera, "front_camera not bridged")
        self.assertEqual(seen, set(), "ground-truth segmentation on the graph")

    def test_infer_reads_camera_only(self):
        subs = re.findall(
            r"create_subscription\(\s*\w+,\s*\"([^\"]+)\"", INFER.read_text()
        )
        self.assertEqual(subs, ["front_camera"])
