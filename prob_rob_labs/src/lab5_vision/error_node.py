#!/usr/bin/env python3
"""Lab 5 Assignment 3: compare camera measurement to Gazebo ground truth."""

import csv
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformException, TransformListener

from vision_geometry import true_measurement, wrapped_angle


LANDMARKS = {
    'red': (8.5, -5.0, 0.25),
    'green': (8.5, 5.0, 0.25),
    'yellow': (-11.5, 5.0, 0.25),
    'magenta': (-11.5, -5.0, 0.25),
    'cyan': (0.0, 0.0, 0.25),
}


def xyz(v):
    return v.x, v.y, v.z


def xyzw(q):
    return q.x, q.y, q.z, q.w


class LandmarkError(Node):
    def __init__(self):
        super().__init__('lab5_landmark_error')
        self.color = self.declare_parameter('landmark_color', 'cyan').value
        self.camera_frame = self.declare_parameter(
            'camera_optical_frame', 'camera_rgb_optical_frame').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        csv_path = self.declare_parameter('csv_path', '').value
        if self.color not in LANDMARKS:
            raise ValueError('Unknown landmark color')
        base = f'/landmark_{self.color}'
        self.true_distance_pub = self.create_publisher(Float64, base+'/true_distance_m', 10)
        self.true_bearing_pub = self.create_publisher(Float64, base+'/true_bearing_rad', 10)
        self.distance_error_pub = self.create_publisher(Float64, base+'/distance_error_m', 10)
        self.bearing_error_pub = self.create_publisher(Float64, base+'/bearing_error_rad', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_tf = None
        self.warned_tf = False
        self.csv_file = None
        self.writer = None
        if csv_path:
            path = Path(csv_path).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = path.open('w', newline='', buffering=1)
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow(['stamp_s','color','measured_distance_m',
                                  'measured_bearing_rad','true_distance_m',
                                  'true_bearing_rad','distance_error_m',
                                  'bearing_error_rad','pixel_height'])
            self.get_logger().info(f'Logging paired measurements to {path}')
        measured = Subscriber(self, Vector3Stamped, base+'/measurement')
        truth = Subscriber(self, PoseStamped, '/tb3/ground_truth/pose')
        self.sync = ApproximateTimeSynchronizer([measured, truth],
                                                queue_size=100, slop=0.12)
        self.sync.registerCallback(self.on_pair)

    def on_pair(self, measured, truth):
        if self.camera_tf is None:
            try:
                self.camera_tf = self.tf_buffer.lookup_transform(
                    self.base_frame, self.camera_frame, Time()).transform
            except TransformException as exc:
                if not self.warned_tf:
                    self.get_logger().warning(f'Waiting for camera TF: {exc}')
                    self.warned_tf = True
                return
        pose = truth.pose
        expected = true_measurement(
            xyz(pose.position), xyzw(pose.orientation),
            xyz(self.camera_tf.translation), xyzw(self.camera_tf.rotation),
            LANDMARKS[self.color])
        if expected is None:
            return
        d_true, b_true = expected
        d_error = measured.vector.x - d_true
        b_error = wrapped_angle(measured.vector.y - b_true)
        self.true_distance_pub.publish(Float64(data=d_true))
        self.true_bearing_pub.publish(Float64(data=b_true))
        self.distance_error_pub.publish(Float64(data=d_error))
        self.bearing_error_pub.publish(Float64(data=b_error))
        if self.writer:
            stamp = measured.header.stamp.sec + measured.header.stamp.nanosec*1e-9
            self.writer.writerow([f'{stamp:.9f}', self.color,
                                  measured.vector.x, measured.vector.y,
                                  d_true, b_true, d_error, b_error,
                                  measured.vector.z])

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = LandmarkError()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
