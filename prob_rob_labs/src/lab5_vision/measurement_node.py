#!/usr/bin/env python3
"""Lab 5 Assignment 2: colored landmark distance and bearing from corners."""

import rclpy
from geometry_msgs.msg import Vector3Stamped
from prob_rob_msgs.msg import Point2DArrayStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float64

from vision_geometry import landmark_pixels, project_landmark


COLORS = {'red', 'green', 'yellow', 'magenta', 'cyan'}


class LandmarkMeasurement(Node):
    def __init__(self):
        super().__init__('lab5_landmark_measurement')
        color = self.declare_parameter('landmark_color', 'cyan').value
        height = self.declare_parameter('landmark_height_m', 0.5).value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera_info').value
        self.optical_frame = self.declare_parameter(
            'camera_optical_frame', 'camera_rgb_optical_frame').value
        self.camera_height = float(self.declare_parameter(
            'camera_height_m', 0.103).value)
        if color not in COLORS or height <= 0:
            raise ValueError('landmark_color or landmark_height_m is invalid')
        self.color = color
        self.height = float(height)
        self.info = None
        base = f'/landmark_{color}'
        self.measurement_pub = self.create_publisher(Vector3Stamped, base+'/measurement', 10)
        self.distance_pub = self.create_publisher(Float64, base+'/distance_m', 10)
        self.bearing_pub = self.create_publisher(Float64, base+'/bearing_rad', 10)
        self.create_subscription(CameraInfo, info_topic, self.on_info, 10)
        self.create_subscription(Point2DArrayStamped, f'/vision_{color}/corners',
                                 self.on_corners, 10)
        self.get_logger().info(f'Listening to /vision_{color}/corners and {info_topic}')

    def on_info(self, msg):
        if msg.width and msg.height and msg.p[0] > 0 and msg.p[5] > 0:
            self.info = msg

    def on_corners(self, msg):
        if self.info is None:
            return
        p = self.info.p
        blob = landmark_pixels(((pt.x, pt.y) for pt in msg.points),
                               self.info.width, self.info.height, p[0], p[5],
                               p[6], self.height, self.camera_height)
        result = project_landmark(blob, p[0], p[5], p[2], self.height)
        if result is None:
            return  # No visible complete cylinder: publish no new measurement.
        measurement = Vector3Stamped()
        measurement.header = msg.header
        # The simulator labels CameraInfo with camera_rgb_frame even though P
        # uses optical image axes; identify the calculated pair accordingly.
        measurement.header.frame_id = self.optical_frame
        measurement.vector.x = result.distance_m
        measurement.vector.y = result.bearing_rad
        measurement.vector.z = result.pixel.height
        self.measurement_pub.publish(measurement)
        self.distance_pub.publish(Float64(data=result.distance_m))
        self.bearing_pub.publish(Float64(data=result.bearing_rad))


def main():
    rclpy.init()
    node = LandmarkMeasurement()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
