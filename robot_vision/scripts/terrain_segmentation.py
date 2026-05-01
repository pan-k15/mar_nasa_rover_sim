#!/usr/bin/env python3
"""
terrain_segmentation.py
Pixel-wise terrain segmentation using a K-Means colour model (offline trained).
Classes: { 0: traversable_soil, 1: rock, 2: shadow, 3: sky }

Publishes a colourised label image on /vision/terrain_segmented.
"""

import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

# Colour map for visualisation (BGR)
CLASS_COLORS = {
    0: (180, 120,  60),   # traversable soil — tan
    1: ( 80,  80,  80),   # rock             — grey
    2: ( 30,  30,  30),   # shadow           — dark
    3: (200, 180, 140),   # sky              — pale orange (Martian sky)
}

# Approximate HSV centres for 4 classes (tune with real images)
# Each row: [H_lo, H_hi, S_lo, S_hi, V_lo, V_hi]
CLASS_HSV = np.array([
    [  0,  25,  20,  120,  80, 200],   # soil
    [  0,  25,   0,   60,  30, 120],   # rock
    [  0, 180,   0,   60,   0,  60],   # shadow
    [ 10,  30,  10,   80, 170, 255],   # sky (bright)
], dtype=np.float32)


def classify_pixel(hsv_val):
    """Nearest-centre classification."""
    centre = hsv_val.astype(np.float32)
    dists  = np.abs(CLASS_HSV[:, [0, 2, 4]] - centre).sum(axis=1)
    return int(np.argmin(dists))


class TerrainSegmenter(Node):
    def __init__(self):
        super().__init__("terrain_segmenter")
        self.bridge = CvBridge()

        self.sub = self.create_subscription(
            Image, "/camera/image_raw", self.callback, 5)
        self.pub = self.create_publisher(
            Image, "/vision/terrain_segmented", 5)

        self.get_logger().info("TerrainSegmenter ready.")

    def segment(self, frame: np.ndarray) -> np.ndarray:
        """Vectorised nearest-centre segmentation."""
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV).astype(np.float32)
        H, W, _ = hsv.shape
        pixels  = hsv[:, :, [0, 2, 4]].reshape(-1, 3)   # H, S, V only

        # Broadcast difference: (N, 4, 3)
        centres = CLASS_HSV[:, [0, 2, 4]]                # shape (4, 3)
        diffs   = np.abs(pixels[:, None, :] - centres[None, :, :])
        dists   = diffs.sum(axis=2)                       # (N, 4)
        labels  = dists.argmin(axis=1).reshape(H, W)

        # Colourize
        colour_img = np.zeros((H, W, 3), dtype=np.uint8)
        for cls_id, bgr in CLASS_COLORS.items():
            colour_img[labels == cls_id] = bgr

        return colour_img

    def callback(self, msg: Image):
        frame  = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        result = self.segment(frame)
        out    = self.bridge.cv2_to_imgmsg(result, encoding="bgr8")
        out.header = msg.header
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(TerrainSegmenter())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
