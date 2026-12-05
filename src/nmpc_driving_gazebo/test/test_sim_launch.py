"""Headless Gazebo closed loop (#10), lane, crossing and speed (#13) scenarios.

Must pass: min clearance >= 0 (obstacle scenarios), no "acados status" warning
from nmpc_node, cmd at 20 Hz +/- 5 %, final speed 10 +/- 0.5 m/s, real-time
factor >= 0.9 (the node runs on a wall timer). Speed scenario: also the mean speed
of the 10 m/s hold and of the 6 m/s hold (25 m to 10 m before each hold ends,
outside the NMPC preview) within 0.5 m/s. Lateral RMS,
peak lateral acceleration, jerk, speed error and commanded acceleration are
printed by scenario_node, not checked.
"""

import re
import time
import unittest
from pathlib import Path

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

RATE_HZ, RATE_TOL = 20.0, 0.05
V_REF, V_TOL = 10.0, 0.5
MIN_RTF = 0.9
TIMEOUT = 90.0  # s, startup + launch ramp + run (8 s, speed: about 16 s)


@pytest.mark.launch_test
@launch_testing.parametrize("scenario", ["lane", "crossing", "speed"])
def generate_test_description(scenario):
    sim = Path(get_package_share_directory("nmpc_driving_gazebo"), "launch", "sim.launch.py")
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim)),
            launch_arguments={"scenario": scenario, "gui": "false"}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


def all_text(proc_output) -> str:
    return "".join(o.text.decode(errors="replace") for o in proc_output)


class TestSim(unittest.TestCase):
    def test_closed_loop(self, proc_output, scenario):
        rclpy.init()
        node = rclpy.create_node("probe")
        cmds = []
        node.create_subscription(
            AckermannDriveStamped, "cmd", lambda m: cmds.append(time.monotonic()), 10
        )
        kpi = None
        try:
            end = time.monotonic() + TIMEOUT
            while time.monotonic() < end and kpi is None:
                rclpy.spin_once(node, timeout_sec=0.05)
                kpi = re.search(r"KPI scenario=\w+ (.*)", all_text(proc_output))
        finally:
            node.destroy_node()
            rclpy.shutdown()

        self.assertIsNotNone(kpi, f"{scenario}: no KPI line within {TIMEOUT} s")
        values = dict(kv.split("=") for kv in kpi.group(1).split())
        values = {k: float(v) for k, v in values.items()}
        print(f"{scenario}: {values}")

        self.assertGreaterEqual(values["rtf"], MIN_RTF, "sim slower than real time: wall-timer node invalid")
        if scenario == "speed":
            self.assertAlmostEqual(values["hold_high_speed"], values["v_high"], delta=V_TOL)
            self.assertAlmostEqual(values["hold_low_speed"], values["v_low"], delta=V_TOL)
        else:
            self.assertGreaterEqual(values["min_clearance"], 0.0)
        self.assertAlmostEqual(values["final_speed"], V_REF, delta=V_TOL)
        self.assertNotIn("acados status", all_text(proc_output))

        window = [t for t in cmds if cmds[0] + 1.0 <= t <= cmds[-1] - 1.0]
        rate = (len(window) - 1) / (window[-1] - window[0])
        print(f"{scenario}: cmd rate {rate:.2f} Hz")
        self.assertAlmostEqual(rate, RATE_HZ, delta=RATE_TOL * RATE_HZ)
