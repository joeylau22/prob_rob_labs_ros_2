"""Compare the localization pose with Gazebo ground truth.

Also publishes the error of odometry aligned once to the ground truth at the
first sample. That alignment is not updated, so the odometry error keeps the
drift that the landmark updates remove from the filter.
"""

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64

from ekf_localization.ekf_core import wrap_angle


def yaw_of(quaternion):
    return float(np.arctan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)))


def pose_of(pose):
    return np.array([pose.position.x, pose.position.y, yaw_of(pose.orientation)], dtype=float)


def inverse_pose(pose):
    x, y, yaw = pose
    c = np.cos(yaw)
    s = np.sin(yaw)
    return np.array([-c * x - s * y, s * x - c * y, wrap_angle(-yaw)], dtype=float)


def compose_pose(left, right):
    x, y, yaw = left
    c = np.cos(yaw)
    s = np.sin(yaw)
    return np.array([
        x + c * right[0] - s * right[1],
        y + s * right[0] + c * right[1],
        wrap_angle(yaw + right[2]),
    ], dtype=float)


class EkfError(Node):

    def __init__(self):
        super().__init__('ekf_error')
        ekf_topic = self.declare_parameter('ekf_topic', '/ekf_pose').value
        truth_topic = self.declare_parameter('truth_topic', '/tb3/ground_truth/pose').value
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        slop = float(self.declare_parameter('slop', 0.08).value)
        self.odom_alignment = None
        self.pubs = {
            name: self.create_publisher(Float64, f'/ekf_error/{name}', 10)
            for name in ('x', 'y', 'yaw', 'distance')
        }
        self.odom_pubs = {
            name: self.create_publisher(Float64, f'/odom_error/{name}', 10)
            for name in ('x', 'y', 'yaw', 'distance')
        }
        ekf = Subscriber(self, PoseWithCovarianceStamped, ekf_topic)
        truth = Subscriber(self, PoseStamped, truth_topic)
        odom = Subscriber(self, Odometry, odom_topic)
        self.sync = ApproximateTimeSynchronizer(
            [ekf, truth, odom], queue_size=50, slop=slop)
        self.sync.registerCallback(self.on_sample)
        self.get_logger().info(
            f'Publishing /ekf_error/* from {ekf_topic} against {truth_topic}')

    def on_sample(self, ekf, truth, odom):
        estimated = pose_of(ekf.pose.pose)
        actual = pose_of(truth.pose)
        odometry = pose_of(odom.pose.pose)
        if self.odom_alignment is None:
            # Freeze the odom-to-world alignment. Later samples then show drift.
            self.odom_alignment = compose_pose(actual, inverse_pose(odometry))
            self.get_logger().info(
                f'Odom aligned to ground truth at ({actual[0]:.2f}, {actual[1]:.2f})')
        self._publish(self.pubs, estimated - actual)
        dead_reckoned = compose_pose(self.odom_alignment, odometry)
        self._publish(self.odom_pubs, dead_reckoned - actual)

    def _publish(self, publishers, error):
        error = np.array(error, dtype=float)
        error[2] = wrap_angle(error[2])
        publishers['x'].publish(Float64(data=float(error[0])))
        publishers['y'].publish(Float64(data=float(error[1])))
        publishers['yaw'].publish(Float64(data=float(error[2])))
        publishers['distance'].publish(Float64(data=float(np.hypot(error[0], error[1]))))


def main():
    rclpy.init()
    node = EkfError()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
