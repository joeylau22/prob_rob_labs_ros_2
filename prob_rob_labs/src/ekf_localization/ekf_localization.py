import json
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from prob_rob_msgs.msg import Point2DArrayStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float64
from tf2_ros import Buffer, TransformListener

from ekf_localization.ekf_core import predict, update
from ekf_localization.variance_model import correct_measurement, estimate_variance
from ekf_localization.vision_geometry import landmark_pixels, project_landmark


def load_map(path):
    """Return {color: landmark} with the fields the measurement model needs."""
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    landmarks = data.get('landmarks', data)
    loaded = {}
    for color, landmark in landmarks.items():
        record = {
            'color': color,
            'x': float(landmark['x']),
            'y': float(landmark['y']),
            'z': float(landmark['z']),
            'height_m': float(landmark['height_m']),
            'radius_m': float(landmark['radius_m']),
            'corners_topic': landmark.get('corners_topic', f'/vision_{color}/corners'),
        }
        if record['height_m'] <= 0.0 or record['radius_m'] <= 0.0:
            raise ValueError(f'Landmark {color} has a non-positive size')
        loaded[color] = record
    if not loaded:
        raise ValueError(f'No landmarks in {path}')
    return loaded


class LandmarkCorrespondence:
    """One corner subscription. The color and map entry are fixed at construction."""

    def __init__(self, node, color, landmark):
        self.node = node
        self.color = color
        self.landmark = landmark
        base = f'/landmark_{color}'
        self.measurement_pub = node.create_publisher(Vector3Stamped, base + '/measurement', 10)
        self.distance_pub = node.create_publisher(Float64, base + '/distance_m', 10)
        self.bearing_pub = node.create_publisher(Float64, base + '/bearing_rad', 10)
        self.subscription = node.create_subscription(
            Point2DArrayStamped, landmark['corners_topic'], self.on_corners, 10)
        node.get_logger().info(
            f'{color} at ({landmark["x"]}, {landmark["y"]}) from {landmark["corners_topic"]}')

    def on_corners(self, msg):
        # Correspondence is the color closed over by this object, not a second topic.
        info = self.node.camera_info
        if info is None:
            return
        landmark = self.landmark
        projection = info.p
        blob = landmark_pixels(
            ((point.x, point.y) for point in msg.points),
            info.width, info.height, projection[0], projection[5],
            projection[6], landmark['height_m'], self.node.camera_height)
        raw = project_landmark(
            blob, projection[0], projection[5], projection[2], landmark['height_m'])
        if raw is None:
            return
        model = self.node.variance_model or None
        try:
            distance, bearing = correct_measurement(raw.distance_m, raw.bearing_rad, model)
            distance_var, bearing_var = estimate_variance(raw.distance_m, raw.bearing_rad, model)
        except ValueError as exc:
            self.node.get_logger().warning(
                f'{self.color} measurement not in the variance model: {exc}',
                throttle_duration_sec=5.0)
            return
        self.node.measurements[self.color] = {
            'stamp': msg.header.stamp,
            'distance_m': distance,
            'bearing_rad': bearing,
            'distance_variance': distance_var,
            'bearing_variance': bearing_var,
            'landmark': landmark,
        }
        measurement = Vector3Stamped()
        measurement.header = msg.header
        measurement.header.frame_id = 'camera_rgb_optical_frame'
        measurement.vector.x = distance
        measurement.vector.y = bearing
        measurement.vector.z = raw.pixel.height
        self.measurement_pub.publish(measurement)
        self.distance_pub.publish(Float64(data=distance))
        self.bearing_pub.publish(Float64(data=bearing))
        self.node.fuse_measurement(
            msg.header.stamp, distance, bearing, distance_var, bearing_var, landmark)
        self.node.get_logger().info(
            f'{self.color}: range {distance:.2f} m, bearing {bearing:.3f} rad, '
            f'var ({distance_var:.4f}, {bearing_var:.5f})',
            throttle_duration_sec=2.0)


class EkfLocalization(Node):

    def __init__(self):
        super().__init__('ekf_localization')
        map_file = self.declare_parameter('map_file', '').value
        self.variance_model = self.declare_parameter('variance_model', '').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera_info').value
        self.camera_height = float(self.declare_parameter('camera_height_m', 0.103).value)
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.camera_frame = self.declare_parameter('camera_frame', 'camera_rgb_frame').value
        # Fallback until TF arrives. Measured from this waffle_pi: 7.6 cm forward.
        self.extrinsic = (
            float(self.declare_parameter('camera_x', 0.076).value),
            float(self.declare_parameter('camera_y', 0.0).value),
            float(self.declare_parameter('camera_yaw', 0.0).value),
        )
        self.initial_pose = np.array([
            float(self.declare_parameter('initial_x', -1.5).value),
            float(self.declare_parameter('initial_y', 0.0).value),
            float(self.declare_parameter('initial_yaw', 0.0).value),
        ])
        std_xy = float(self.declare_parameter('initial_std_xy', 0.05).value)
        std_yaw = float(self.declare_parameter('initial_std_yaw', 0.05).value)
        self.alphas = (
            float(self.declare_parameter('alpha1', 0.05).value),
            float(self.declare_parameter('alpha2', 0.05).value),
            float(self.declare_parameter('alpha3', 0.05).value),
            float(self.declare_parameter('alpha4', 0.05).value),
        )
        self.omega_threshold = float(self.declare_parameter('omega_threshold', 1e-4).value)
        if not map_file:
            raise ValueError('map_file parameter is required')
        self.landmarks = load_map(map_file)
        self.camera_info = None
        self.measurements = {}
        self.state = self.initial_pose.copy()
        self.covariance = np.diag([std_xy ** 2, std_xy ** 2, std_yaw ** 2])
        self.state_time = None
        self.state_stamp = None
        self.velocity = (0.0, 0.0)
        self.last_odom_time = None
        self.initialized = False
        self.camera_from_tf = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/ekf_pose', 10)
        # Measurement updates only. Prediction-only poses stay on /ekf_pose, so the
        # map-to-odom transform can ignore dead reckoning.
        update_topic = self.declare_parameter('update_topic', '/ekf_update').value
        self.update_pub = self.create_publisher(PoseWithCovarianceStamped, update_topic, 10)
        self.create_subscription(CameraInfo, info_topic, self.on_camera_info, 10)
        self.create_subscription(Odometry, odom_topic, self.on_odom, 10)
        self.correspondences = [
            LandmarkCorrespondence(self, color, landmark)
            for color, landmark in self.landmarks.items()
        ]
        self.get_logger().info(
            f'Loaded {len(self.landmarks)} landmarks from {map_file}; '
            f'initial pose ({self.initial_pose[0]:.3f}, {self.initial_pose[1]:.3f}, '
            f'{self.initial_pose[2]:.3f}), predicting from {odom_topic}')

    def on_camera_info(self, msg):
        if msg.width and msg.height and msg.p[0] > 0.0 and msg.p[5] > 0.0:
            self.camera_info = msg

    def on_odom(self, msg):
        # Odometry and landmarks are not synchronized. Predict on every sample
        # so the pose keeps moving while no landmark is in view.
        stamp = msg.header.stamp
        t = _stamp_sec(stamp)
        if self.last_odom_time is not None and t < self.last_odom_time:
            return
        if self.initialized and t < self.state_time:
            return
        self.last_odom_time = t
        self.velocity = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        if not self.initialized:
            return
        self._predict_to(t)
        self.state_stamp = stamp
        self._publish_pose()

    def fuse_measurement(self, stamp, distance, bearing, distance_var, bearing_var, landmark):
        t = _stamp_sec(stamp)
        self._refresh_camera_extrinsic()
        if not self.initialized:
            # The first sighting only starts the clock. Fusing it would compare
            # a measurement against a prediction that has no time base.
            self.initialized = True
            self.state_time = t
            self.state_stamp = stamp
            self._publish_pose()
            self.get_logger().info(
                'State clock set from the first landmark; that measurement is not fused')
            return
        if t < self.state_time:
            self.get_logger().warning(
                'Dropping a landmark measurement older than the filter state',
                throttle_duration_sec=5.0)
            return
        self._predict_to(t)
        measurement = np.array([distance, bearing])
        noise = np.diag([max(distance_var, 1e-12), max(bearing_var, 1e-12)])
        self.state, self.covariance = update(
            self.state, self.covariance, measurement, noise,
            (landmark['x'], landmark['y']), self.extrinsic)
        self.state_stamp = stamp
        self._publish_pose(measurement=True)

    def _predict_to(self, t):
        dt = t - self.state_time
        if dt == 0.0:
            return
        v, omega = self.velocity
        self.state, self.covariance = predict(
            self.state, self.covariance, v, omega, dt, self.alphas, self.omega_threshold)
        self.state_time = t

    def _refresh_camera_extrinsic(self):
        if self.camera_from_tf:
            return
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, self.camera_frame, rclpy.time.Time())
        except Exception:
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = np.arctan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z))
        self.extrinsic = (translation.x, translation.y, float(yaw))
        self.camera_from_tf = True
        self.get_logger().info(
            f'{self.camera_frame} in {self.base_frame}: '
            f'x={translation.x:.4f} m, y={translation.y:.4f} m, yaw={yaw:.4f} rad')

    def _publish_pose(self, measurement=False):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.state_stamp
        msg.header.frame_id = 'map'
        x, y, yaw = self.state
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = float(np.sin(yaw * 0.5))
        msg.pose.pose.orientation.w = float(np.cos(yaw * 0.5))
        covariance = [0.0] * 36
        # Pose covariance order is x, y, z, roll, pitch, yaw.
        slots = (0, 1, 5)
        for row, pose_row in enumerate(slots):
            for col, pose_col in enumerate(slots):
                covariance[pose_row * 6 + pose_col] = float(self.covariance[row, col])
        msg.pose.covariance = covariance
        self.pose_pub.publish(msg)
        if measurement:
            self.update_pub.publish(msg)


def _stamp_sec(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def main():
    rclpy.init()
    node = EkfLocalization()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
