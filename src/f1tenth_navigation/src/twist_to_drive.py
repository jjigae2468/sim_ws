#!/usr/bin/env python3
"""
Twist to AckermannDrive converter for F1TENTH
Converts geometry_msgs/Twist from Nav2 to ackermann_msgs/AckermannDriveStamped
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from ackermann_msgs.msg import AckermannDriveStamped


class TwistToDrive(Node):
    def __init__(self):
        super().__init__("twist_to_drive")
        
        # Parameters
        self.declare_parameter("wheelbase", 0.33)
        self.declare_parameter("max_steering_angle", 0.5)
        
        self.wheelbase = self.get_parameter("wheelbase").value
        self.max_steer = self.get_parameter("max_steering_angle").value
        
        # Subscribers and publishers
        self.cmd_sub = self.create_subscription(
            Twist, "/cmd_vel", self.cmd_callback, 10
        )
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, "/drive", 10
        )
        
        self.get_logger().info(
            f"TwistToDrive: wheelbase={self.wheelbase}m, max_steer={self.max_steer}rad"
        )

    def cmd_callback(self, msg: Twist):
        """Convert Twist to Ackermann drive command"""
        v = float(msg.linear.x)
        w = float(msg.angular.z)

        drive = AckermannDriveStamped()
        drive.header.stamp = self.get_clock().now().to_msg()
        drive.header.frame_id = "base_link"
        drive.drive.speed = v

        # Calculate steering angle from angular velocity
        # Using bicycle model: w = v * tan(delta) / L
        # Therefore: delta = atan(w * L / v)
        steer = 0.0
        if abs(v) > 1e-3:
            steer = math.atan(self.wheelbase * w / v)
        
        # Saturate steering
        steer = max(-self.max_steer, min(self.max_steer, steer))

        drive.drive.steering_angle = steer
        self.drive_pub.publish(drive)


def main(args=None):
    rclpy.init(args=args)
    node = TwistToDrive()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()