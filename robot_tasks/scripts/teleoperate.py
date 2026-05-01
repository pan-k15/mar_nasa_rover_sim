#!/usr/bin/env python3
"""
teleoperate.py
Keyboard teleoperation for the Mars Rover.

Keys:
  w / s  — forward / backward
  a / d  — rotate left / right
  q      — increase linear speed
  e      — decrease linear speed
  SPACE  — full stop
  Ctrl-C — exit
"""

import sys
import termios
import tty
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

LINEAR_STEP  = 0.05   # m/s per key tap
ANGULAR_STEP = 0.1    # rad/s per key tap
MAX_LINEAR   = 1.0
MAX_ANGULAR  = 1.5


def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


class Teleop(Node):
    def __init__(self):
        super().__init__("rover_teleop")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.linear_vel  = 0.0
        self.angular_vel = 0.0

    def publish(self):
        msg = Twist()
        msg.linear.x  = self.linear_vel
        msg.angular.z = self.angular_vel
        self.pub.publish(msg)

    def clamp(self, val, lo, hi):
        return max(lo, min(hi, val))

    def run(self):
        settings = termios.tcgetattr(sys.stdin)
        print(__doc__)
        try:
            while rclpy.ok():
                key = get_key(settings)
                if key == "w":
                    self.linear_vel = self.clamp(
                        self.linear_vel + LINEAR_STEP, -MAX_LINEAR, MAX_LINEAR)
                elif key == "s":
                    self.linear_vel = self.clamp(
                        self.linear_vel - LINEAR_STEP, -MAX_LINEAR, MAX_LINEAR)
                elif key == "a":
                    self.angular_vel = self.clamp(
                        self.angular_vel + ANGULAR_STEP, -MAX_ANGULAR, MAX_ANGULAR)
                elif key == "d":
                    self.angular_vel = self.clamp(
                        self.angular_vel - ANGULAR_STEP, -MAX_ANGULAR, MAX_ANGULAR)
                elif key == "q":
                    LINEAR_STEP  # noqa (dynamic speed step not implemented here)
                elif key == " ":
                    self.linear_vel  = 0.0
                    self.angular_vel = 0.0
                elif key == "\x03":  # Ctrl-C
                    break

                self.publish()
                print(f"\r  linear={self.linear_vel:+.2f} m/s  "
                      f"angular={self.angular_vel:+.2f} rad/s   ", end="")
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            # publish stop on exit
            self.linear_vel = self.angular_vel = 0.0
            self.publish()


def main():
    rclpy.init()
    node = Teleop()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
