"""Learned lane mask node (#25): front_camera (rgb8) -> lane_mask (mono8, 0/1).

pixi run -e vision-cuda python vision/infer.py <model>
  model: `threshold` (white pixels, the pipeline check) or a checkpoint from
  vision/train.py (cnn or segformer, recorded in the checkpoint).

The image is downsampled to the training size (320x180), segmented, and the
mask upsampled back to the camera size, so lane_node sees the same contract as
the ground-truth topic: one label per pixel, same header (stamp) as the RGB frame.
"""

import sys
import time

import numpy as np
import rclpy
import torch
from rclpy.node import Node
from sensor_msgs.msg import Image

torch.set_num_threads(2)  # leave the CPU to Gazebo and nmpc_node
SIZE = (180, 320)  # training image size (h, w)
DEV = torch.device("cuda" if torch.cuda.is_available() else "cpu")


def load(model: str):
    """Callable: uint8 (h, w, 3) at SIZE -> bool (h, w) lane mask."""
    if model == "threshold":
        return lambda rgb: (rgb.min(axis=2) > 200) & (np.arange(rgb.shape[0])[:, None] > 64)  # below the horizon
    from models import load_checkpoint

    net = load_checkpoint(model).to(DEV).eval()

    def run(rgb):
        x = torch.from_numpy(rgb).permute(2, 0, 1)[None].to(DEV).float() / 255.0
        with torch.no_grad():
            return (net(x)[0].argmax(0) == 1).cpu().numpy()

    print(f"lane_infer: {model} on {DEV}", flush=True)
    run(np.zeros((*SIZE, 3), np.uint8))  # warm-up: the first CUDA call is slow
    return run


class Infer(Node):
    def __init__(self, model: str):
        super().__init__("lane_infer")
        self.model = load(model)
        self.pub = self.create_publisher(Image, "lane_mask", 1)
        self.create_subscription(Image, "front_camera", self.on_image, 1)
        self.times = []

    def on_image(self, msg: Image):
        t0 = time.perf_counter()
        rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
        fy, fx = msg.height // SIZE[0], msg.width // SIZE[1]
        # block mean, as record_node.py made the training images (640x360 -> 320x180)
        small = rgb.reshape(SIZE[0], fy, SIZE[1], fx, 3).mean(axis=(1, 3)).round().astype(np.uint8)
        mask = self.model(small).astype(np.uint8)
        full = np.repeat(np.repeat(mask, fy, 0), fx, 1)
        out = Image(
            header=msg.header,
            height=msg.height,
            width=msg.width,
            encoding="mono8",
            step=msg.width,
            data=full.tobytes(),
        )
        self.pub.publish(out)
        self.times.append(time.perf_counter() - t0)
        if len(self.times) == 100:
            ms = 1e3 * np.array(self.times)
            self.get_logger().info(
                f"inference ms p50 {np.median(ms):.1f} p99 {np.percentile(ms, 99):.1f}"
            )
            self.times = []


def main():
    rclpy.init()
    rclpy.spin(Infer(sys.argv[1] if len(sys.argv) > 1 else "threshold"))


if __name__ == "__main__":
    main()
