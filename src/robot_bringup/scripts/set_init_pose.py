#!/usr/bin/env python3
"""发布初始位姿，帮助 AMCL 初始化定位"""
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


class InitialPosePublisher(Node):
    def __init__(self):
        super().__init__("set_init_pose")
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.timer = self.create_timer(0.5, self.publish_pose)
        self.count = 0
        self.get_logger().info("Waiting 8s for AMCL to start...")
        time.sleep(8.0)

    def publish_pose(self):
        if self.count >= 10:
            self.get_logger().info("Initial pose publishing done")
            self.destroy_node()
            return

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.pose.position.x = 0.0
        pose.pose.pose.position.y = 0.0
        pose.pose.pose.position.z = 0.0
        pose.pose.pose.orientation.w = 1.0
        # 协方差 (中等置信度)
        pose.pose.covariance[0] = 0.25
        pose.pose.covariance[7] = 0.25
        pose.pose.covariance[35] = 0.0685

        self.pub.publish(pose)
        self.count += 1
        self.get_logger().info(f"Published initial pose ({self.count}/10)")


def main():
    rclpy.init()
    node = InitialPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
