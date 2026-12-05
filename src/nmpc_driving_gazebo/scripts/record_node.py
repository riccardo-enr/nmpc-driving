#!/usr/bin/python3
"""Dataset recorder (#25): paired front_camera RGB + ground-truth lane_mask.

Pairs the two images on equal header stamps, keeps every `every`-th pair
(20 Hz camera / 4 = 5 Hz) and saves them downsampled 2x to `out_dir`:
rgb_NNNNN.png (2x2 mean) and mask_NNNNN.png (0/1, 2x2 max: 1-2 px lines
survive). meta.csv: index, stamp, odom x, y, psi, vx. Logs the unpaired count
at shutdown.
"""

import csv
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from PIL import Image as Png
from rclpy.node import Node
from scenario_node import yaw
from sensor_msgs.msg import Image


def image(msg: Image) -> np.ndarray:
    ch = msg.step // msg.width
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, ch)


def half(a: np.ndarray, how) -> np.ndarray:
    """2x downsample of (h, w, ...) by `how` (np.mean / np.max) over 2x2 blocks."""
    h, w = a.shape[0] // 2 * 2, a.shape[1] // 2 * 2
    a = a[:h, :w].reshape(h // 2, 2, w // 2, 2, *a.shape[2:])
    return how(a, axis=(1, 3))


class Recorder(Node):
    def __init__(self):
        super().__init__("record_node")
        self.out = Path(self.declare_parameter("out_dir", "data/lane/run").value)
        self.every = self.declare_parameter("every", 4).value
        self.out.mkdir(parents=True, exist_ok=True)
        self.meta = open(self.out / "meta.csv", "w", newline="")
        self.csv = csv.writer(self.meta)
        self.csv.writerow(["index", "stamp", "x", "y", "psi", "vx"])
        self.rgb, self.mask, self.odom = {}, {}, None
        self.pairs = self.saved = self.dropped = 0
        self.create_subscription(
            Image, "front_camera", lambda m: self.add(self.rgb, m), 5
        )
        self.create_subscription(
            Image, "lane_mask", lambda m: self.add(self.mask, m), 5
        )
        self.create_subscription(
            Odometry, "odom", lambda m: setattr(self, "odom", m), 10
        )

    def add(self, buf: dict, msg: Image):
        t = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        buf[t] = msg
        if t in self.rgb and t in self.mask:
            self.save(self.rgb.pop(t), self.mask.pop(t))
        for b in (self.rgb, self.mask):  # drop stale halves (> 1 s old)
            for k in [k for k in b if k[0] < t[0] - 1]:
                del b[k]
                self.dropped += 1

    def save(self, rgb: Image, mask: Image):
        self.pairs += 1
        if self.odom is None or (self.pairs - 1) % self.every:
            return
        i = self.saved
        Png.fromarray(
            half(image(rgb)[..., :3].astype(np.float32), np.mean)
            .round()
            .astype(np.uint8)
        ).save(self.out / f"rgb_{i:05d}.png")
        Png.fromarray(half((image(mask)[..., 0] == 1).astype(np.uint8), np.max)).save(
            self.out / f"mask_{i:05d}.png"
        )
        p = self.odom.pose.pose
        s = rgb.header.stamp
        self.csv.writerow(
            [
                i,
                f"{s.sec + 1e-9 * s.nanosec:.3f}",
                f"{p.position.x:.3f}",
                f"{p.position.y:.3f}",
                f"{yaw(p.orientation):.4f}",
                f"{self.odom.twist.twist.linear.x:.3f}",
            ]
        )
        self.saved += 1

    def close(self):
        self.meta.close()
        self.get_logger().info(
            f"saved {self.saved} of {self.pairs} pairs; unpaired {self.dropped + len(self.rgb) + len(self.mask)}"
        )


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.close()


if __name__ == "__main__":
    main()
