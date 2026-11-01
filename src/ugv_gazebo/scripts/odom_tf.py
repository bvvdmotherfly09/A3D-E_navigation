#!/usr/bin/env python3
"""Publish TF from the Gazebo track-odometry message.

The TrackedVehicle system publishes nav_msgs/Odometry on /odom but no TF.
This small relay completes the tree:

    map --(static)--> odom --(this node)--> base_link --(robot_state_publisher)--> sensors
"""

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import tf2_ros


class OdomTf(Node):
    def __init__(self) -> None:
        super().__init__('odom_tf')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_map_to_odom', True)
        self.declare_parameter('map_frame', 'map')

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value

        self.tf_broadcaster = TransformBroadcaster(self)
        if self.get_parameter('publish_map_to_odom').value:
            self.static_broadcaster = StaticTransformBroadcaster(self)
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = self.get_parameter('map_frame').value
            t.child_frame_id = self.odom_frame
            t.transform.rotation.w = 1.0
            self.static_broadcaster.sendTransform(t)

        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.on_odom, 10)

    def on_odom(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self.tf_broadcaster.sendTransform(t)


def main() -> None:
    rclpy.init()
    node = OdomTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
