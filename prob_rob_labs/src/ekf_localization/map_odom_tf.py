"""Publish map -> odom at a fixed rate.

The transform is recomputed only when the filter incorporates a landmark.
Prediction-only poses on /ekf_pose do not move the odometry frame.
"""

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from ekf_localization.ekf_core import map_odom_transform


class MapOdomTf(Node):

    def __init__(self):
        super().__init__('map_odom_tf')
        update_topic = self.declare_parameter('update_topic', '/ekf_update').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        rate = float(self.declare_parameter('publish_rate_hz', 30.0).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.transform = None
        self.create_subscription(
            PoseWithCovarianceStamped, update_topic, self.on_measurement, 10)
        self.create_timer(1.0 / rate, self.publish)
        self.get_logger().info(
            f'{self.map_frame} -> {self.odom_frame} at {rate:.0f} Hz, '
            f'updated from {update_topic}')

    def on_measurement(self, msg):
        odom_pose = self._odom_pose(msg.header.stamp)
        if odom_pose is None:
            return
        pose = msg.pose.pose
        translation, quaternion = map_odom_transform(
            (pose.position.x, pose.position.y, pose.position.z),
            (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            odom_pose[0], odom_pose[1])
        stamped = TransformStamped()
        stamped.header.frame_id = self.map_frame
        stamped.child_frame_id = self.odom_frame
        stamped.transform.translation.x = float(translation[0])
        stamped.transform.translation.y = float(translation[1])
        stamped.transform.translation.z = float(translation[2])
        stamped.transform.rotation.x = float(quaternion[0])
        stamped.transform.rotation.y = float(quaternion[1])
        stamped.transform.rotation.z = float(quaternion[2])
        stamped.transform.rotation.w = float(quaternion[3])
        self.transform = stamped
        self.get_logger().info(
            f'{self.map_frame} -> {self.odom_frame} '
            f'({translation[0]:.3f}, {translation[1]:.3f}, {translation[2]:.3f})',
            throttle_duration_sec=2.0)

    def _odom_pose(self, stamp):
        queries = [Time.from_msg(stamp), Time()]
        last_error = None
        for when in queries:
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.odom_frame, self.base_frame, when,
                    timeout=Duration(seconds=0.05))
            except TransformException as exc:
                last_error = exc
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            return (
                (translation.x, translation.y, translation.z),
                (rotation.x, rotation.y, rotation.z, rotation.w),
            )
        self.get_logger().warning(
            f'No {self.odom_frame} -> {self.base_frame} transform: {last_error}',
            throttle_duration_sec=2.0)
        return None

    def publish(self):
        if self.transform is None:
            return
        self.transform.header.stamp = self.get_clock().now().to_msg()
        self.broadcaster.sendTransform(self.transform)


def main():
    rclpy.init()
    node = MapOdomTf()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
