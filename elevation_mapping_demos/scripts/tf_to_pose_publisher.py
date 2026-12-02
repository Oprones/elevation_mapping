#!/usr/bin/env python3

import geometry_msgs.msg
import rclpy
from rclpy.node import Node
import tf2_ros


class TfToPosePublisher(Node):
    """Listens to a transform between from_frame and to_frame and publishes it as a pose with zero covariance."""

    def __init__(self):
        super().__init__('tf_to_pose_publisher')
        self.declare_parameter('from_frame', 'map')
        self.declare_parameter('to_frame', 'base_link')
        self.from_frame = self.get_parameter('from_frame').get_parameter_value().string_value
        self.to_frame = self.get_parameter('to_frame').get_parameter_value().string_value
        pose_name = f'{self.to_frame}_pose'

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(
            geometry_msgs.msg.PoseWithCovarianceStamped, pose_name, 10)
        self.timer = self.create_timer(0.05, self.callback)

    def callback(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.from_frame, self.to_frame, rclpy.time.Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return

        pose = geometry_msgs.msg.PoseWithCovarianceStamped()
        pose.header.stamp = transform.header.stamp
        pose.header.frame_id = self.from_frame
        pose.pose.pose.position.x = transform.transform.translation.x
        pose.pose.pose.position.y = transform.transform.translation.y
        pose.pose.pose.position.z = transform.transform.translation.z
        pose.pose.pose.orientation = transform.transform.rotation
        pose.pose.covariance = [0.0] * 36
        self.publisher.publish(pose)


def main(args=None):
    rclpy.init(args=args)
    node = TfToPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
