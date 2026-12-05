"""Launch test for nmpc_node (#1): a fake plant closes the loop on the lane
scenario of the gtest.

Checks: no cmd before the first reference (odom and steer already flowing),
cmd at 20 Hz +/- 5 %, and the car passes the obstacle with clearance >= 0.
"""

import math
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from launch.actions import ExecuteProcess
from nav_msgs.msg import Odometry
from nmpc_driving_msgs.msg import Reference

REF_DELAY = 2.0  # s, reference held back by the fake plant
RUN_TIME = REF_DELAY + 9.0  # s, the scenario lasts 8 s from the first cmd
RATE_HZ, RATE_TOL = 20.0, 0.05
# lane scenario (test/scenario.hpp): obstacle at (40, 0), 1 m radius, 0.98 m half-width
OBSTACLE_X, OBSTACLE_Y, OBSTACLE_R, HALF_WIDTH = 40.0, 0.0, 1.0, 0.98


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription(
        [
            ExecuteProcess(cmd=[os.environ["NMPC_NODE"]], output="screen"),
            ExecuteProcess(
                cmd=[
                    os.environ["FAKE_PLANT"],
                    "--ros-args",
                    "-p",
                    f"reference_delay:={REF_DELAY}",
                ],
                output="screen",
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    )


class TestNmpcNode(unittest.TestCase):
    def test_closed_loop(self):
        rclpy.init()
        node = rclpy.create_node("probe")
        cmds, refs, odoms = [], [], []
        node.create_subscription(
            AckermannDriveStamped, "cmd", lambda m: cmds.append(time.monotonic()), 10
        )
        node.create_subscription(
            Reference, "reference", lambda m: refs.append(time.monotonic()), 10
        )
        node.create_subscription(
            Odometry,
            "odom",
            lambda m: odoms.append(
                (time.monotonic(), m.pose.pose.position.x, m.pose.pose.position.y)
            ),
            10,
        )
        try:
            end = time.monotonic() + RUN_TIME
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)
        finally:
            node.destroy_node()
            rclpy.shutdown()

        self.assertTrue(odoms and refs and cmds, "missing odom, reference or cmd")

        # no cmd while only odom and steer are available
        self.assertGreater(refs[0] - odoms[0][0], 0.5 * REF_DELAY, "no input-free window observed")
        early = [t for t in cmds if t < refs[0]]
        self.assertEqual(early, [], f"{len(early)} cmd before the first reference")

        # rate over the steady part (skip the first and last second)
        window = [t for t in cmds if cmds[0] + 1.0 <= t <= cmds[-1] - 1.0]
        rate = (len(window) - 1) / (window[-1] - window[0])
        print(f"cmd rate {rate:.2f} Hz over {len(window)} messages")
        self.assertAlmostEqual(rate, RATE_HZ, delta=RATE_TOL * RATE_HZ)

        # closed loop: past the obstacle without touching it
        clearance = min(
            math.hypot(x - OBSTACLE_X, y - OBSTACLE_Y) - OBSTACLE_R - HALF_WIDTH
            for _, x, y in odoms
        )
        print(f"min clearance {clearance:.3f} m, final x {odoms[-1][1]:.1f} m")
        self.assertGreaterEqual(clearance, 0.0)
        self.assertGreater(odoms[-1][1], OBSTACLE_X + 20.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(
            proc_info, allowable_exit_codes=[0, -2, -15]
        )
