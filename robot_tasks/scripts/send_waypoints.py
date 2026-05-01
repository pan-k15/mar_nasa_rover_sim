#!/usr/bin/env python3
"""
send_waypoints.py
Publishes a list of goal poses to /goal_pose for quick testing.
Usage:  ros2 run robot_tasks send_waypoints.py
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import TransformBroadcaster
import math
import time


WAYPOINTS = [
    (3.0,  0.0, 0.0),
    (5.0,  5.0, math.pi / 2),
    (-2.0, 4.0, math.pi),
]


class WaypointPublisher(Node):
    def __init__(self):
        super().__init__("waypoint_publisher")
        self.pub = self.create_publisher(PoseStamped, "/goal_pose", 10)

    def send_all(self):
        for i, (x, y, yaw) in enumerate(WAYPOINTS):
            self.get_logger().info(
                f"Publishing WP {i+1}: ({x:.1f}, {y:.1f}, yaw={yaw:.2f})")
            msg = PoseStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.position.x = float(x)
            msg.pose.position.y = float(y)

            cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
            msg.pose.orientation.w = cy
            msg.pose.orientation.z = sy

            self.pub.publish(msg)
            time.sleep(1.0)


def main():
    rclpy.init()
    node = WaypointPublisher()
    node.send_all()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
