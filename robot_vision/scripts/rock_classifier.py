#!/usr/bin/env python3
"""
rock_classifier.py
Classifies rocks in camera images using OpenCV colour + contour heuristics.
Publishes vision_msgs/Detection2DArray on /vision/rock_detections.

Replace the heuristic with a YOLO or MobileNet model by loading it with
cv2.dnn.readNet() and swapping the detect() method.
"""

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge


# Mars rock HSV ranges (reddish-brown, adjust per lighting conditions)
ROCK_HSV_LOW  = np.array([  0, 30,  40])
ROCK_HSV_HIGH = np.array([ 25, 255, 200])

MIN_CONTOUR_AREA = 500   # pixels²
MAX_CONTOUR_AREA = 50_000


class RockClassifier(Node):
    def __init__(self):
        super().__init__("rock_classifier")

        self.declare_parameter("confidence_threshold", 0.6)
        self.declare_parameter("debug_image", True)

        self.conf_thresh  = self.get_parameter("confidence_threshold").value
        self.debug_image  = self.get_parameter("debug_image").value

        self.bridge = CvBridge()

        self.image_sub = self.create_subscription(
            Image, "/camera/image_raw", self.image_callback, 10)

        self.det_pub = self.create_publisher(
            Detection2DArray, "/vision/rock_detections", 10)

        if self.debug_image:
            self.debug_pub = self.create_publisher(
                Image, "/vision/rock_debug_image", 10)

        self.get_logger().info("RockClassifier ready.")

    def detect(self, frame: np.ndarray):
        """
        Simple colour + morphology detection.
        Returns list of (x, y, w, h, confidence) bounding boxes.
        """
        hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask  = cv2.inRange(hsv, ROCK_HSV_LOW, ROCK_HSV_HIGH)
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        mask  = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        mask  = cv2.morphologyEx(mask, cv2.MORPH_OPEN,  kernel)

        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        results = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if not (MIN_CONTOUR_AREA < area < MAX_CONTOUR_AREA):
                continue

            x, y, w, h = cv2.boundingRect(cnt)

            # Rough confidence based on aspect ratio (rocks tend to be ~square)
            aspect = min(w, h) / max(w, h) if max(w, h) > 0 else 0
            conf   = float(aspect)

            if conf >= self.conf_thresh:
                results.append((x, y, w, h, conf))

        return results

    def image_callback(self, msg: Image):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        boxes = self.detect(frame)

        det_array = Detection2DArray()
        det_array.header = msg.header

        for (x, y, w, h, conf) in boxes:
            det = Detection2D()
            det.header = msg.header
            det.bbox.center.position.x = float(x + w / 2)
            det.bbox.center.position.y = float(y + h / 2)
            det.bbox.size_x = float(w)
            det.bbox.size_y = float(h)

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = "rock"
            hyp.hypothesis.score    = conf
            det.results.append(hyp)
            det_array.detections.append(det)

        self.det_pub.publish(det_array)

        if self.debug_image:
            debug = frame.copy()
            for (x, y, w, h, conf) in boxes:
                cv2.rectangle(debug, (x, y), (x + w, y + h), (0, 200, 50), 2)
                cv2.putText(debug, f"rock {conf:.2f}",
                            (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX,
                            0.5, (0, 200, 50), 1)
            self.debug_pub.publish(
                self.bridge.cv2_to_imgmsg(debug, encoding="bgr8"))


def main():
    rclpy.init()
    rclpy.spin(RockClassifier())
    rclpy.shutdown()


if __name__ == "__main__":
    main()
