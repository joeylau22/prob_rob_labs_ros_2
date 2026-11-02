import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState

# State is [theta, x, y, v, omega]. Wheel and gyro readings observe only v and omega.
STATE_DIM = 5


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def wrap_angle(angle: float) -> float:
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)


def forgetting_factor(dt: float, tau: float) -> float:
    # a = 0.1^(dt/tau), from the 90% rise time measured in Assignment 3.
    if tau <= 0.0:
        return 0.0
    return float(0.1 ** (dt / tau))


def measurement_matrix(wheel_radius: float, robot_radius: float) -> np.ndarray:
    # z = [omega_right, omega_left, omega_gyro] = C x
    inv_r = 1.0 / wheel_radius
    arm = robot_radius / wheel_radius
    return np.array([
        [0.0, 0.0, 0.0, inv_r, arm],
        [0.0, 0.0, 0.0, inv_r, -arm],
        [0.0, 0.0, 0.0, 0.0, 1.0],
    ])


def predict(state, command, dt, gain_v, gain_w, tau_v, tau_w):
    """One step of x+ = f(x) + B u. Returns the new state and df/dx."""
    theta, px, py, vel, omega = state
    a_v = forgetting_factor(dt, tau_v)
    a_w = forgetting_factor(dt, tau_w)
    new_state = np.array([
        theta + omega * dt,
        px + vel * dt * np.cos(theta),
        py + vel * dt * np.sin(theta),
        a_v * vel + gain_v * (1.0 - a_v) * command[0],
        a_w * omega + gain_w * (1.0 - a_w) * command[1],
    ])
    jacobian = np.array([
        [1.0, 0.0, 0.0, 0.0, dt],
        [-vel * dt * np.sin(theta), 1.0, 0.0, dt * np.cos(theta), 0.0],
        [vel * dt * np.cos(theta), 0.0, 1.0, dt * np.sin(theta), 0.0],
        [0.0, 0.0, 0.0, a_v, 0.0],
        [0.0, 0.0, 0.0, 0.0, a_w],
    ])
    return new_state, jacobian


def update(state, covariance, measurement, meas_matrix, meas_noise):
    """Linear measurement update. Covariance uses the Joseph form."""
    innovation = measurement - meas_matrix @ state
    innovation_cov = meas_matrix @ covariance @ meas_matrix.T + meas_noise
    gain = covariance @ meas_matrix.T @ np.linalg.inv(innovation_cov)
    new_state = state + gain @ innovation
    identity = np.eye(STATE_DIM)
    residual_gain = identity - gain @ meas_matrix
    new_cov = residual_gain @ covariance @ residual_gain.T + gain @ meas_noise @ gain.T
    new_cov = 0.5 * (new_cov + new_cov.T)
    return new_state, new_cov


def yaw_to_quaternion(yaw: float):
    return 0.0, 0.0, float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0))


def pack_pose_covariance(covariance: np.ndarray) -> list:
    # Odometry pose order is x, y, z, roll, pitch, yaw.
    # State order is theta, x, y, v, omega. z, roll, and pitch stay zero.
    pose_from_state = {0: 1, 1: 2, 5: 0}
    packed = [0.0] * 36
    for row, state_row in pose_from_state.items():
        for col, state_col in pose_from_state.items():
            packed[row * 6 + col] = float(covariance[state_row, state_col])
    return packed


def pack_twist_covariance(covariance: np.ndarray) -> list:
    # Twist order is vx, vy, vz, wx, wy, wz. Only vx and wz are in the state.
    twist_from_state = {0: 3, 5: 4}
    packed = [0.0] * 36
    for row, state_row in twist_from_state.items():
        for col, state_col in twist_from_state.items():
            packed[row * 6 + col] = float(covariance[state_row, state_col])
    return packed


class EkfOdom(Node):

    def __init__(self):
        super().__init__('ekf_odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('odom_topic', '/ekf_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('left_wheel_joint', 'wheel_left_joint')
        self.declare_parameter('right_wheel_joint', 'wheel_right_joint')
        self.declare_parameter('wheel_radius', 0.033)
        self.declare_parameter('robot_radius', 0.07175)
        self.declare_parameter('tau_v', 0.280)
        self.declare_parameter('tau_w', 0.036)
        self.declare_parameter('gain_v', 0.997)
        self.declare_parameter('gain_w', 1.0)
        self.declare_parameter('cmd_timeout', 1.0)
        self.declare_parameter('sync_slop', 0.02)
        # Wheel rates are tens of rad/s. A few tenths of a rad/s of encoder
        # noise is variance of about 0.1. The gyro variance comes from the IMU.
        self.declare_parameter('encoder_variance', 0.1)
        self.declare_parameter('gyro_variance_floor', 1.0e-6)

        self.cmd_topic = self.get_parameter('cmd_vel_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.joint_topic = self.get_parameter('joint_states_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.left_joint = self.get_parameter('left_wheel_joint').value
        self.right_joint = self.get_parameter('right_wheel_joint').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.robot_radius = self.get_parameter('robot_radius').value
        self.tau_v = self.get_parameter('tau_v').value
        self.tau_w = self.get_parameter('tau_w').value
        self.gain_v = self.get_parameter('gain_v').value
        self.gain_w = self.get_parameter('gain_w').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.encoder_variance = self.get_parameter('encoder_variance').value
        self.gyro_variance_floor = self.get_parameter('gyro_variance_floor').value
        slop = self.get_parameter('sync_slop').value

        self.meas_matrix = measurement_matrix(self.wheel_radius, self.robot_radius)
        self.state = np.zeros(STATE_DIM)
        self.covariance = np.diag([0.01, 0.01, 0.01, 0.05, 0.05])
        self.last_stamp = None
        self.cmd = np.zeros(2)
        self.cmd_time = None
        self.update_count = 0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.pub = self.create_publisher(Odometry, self.odom_topic, qos)
        self.create_subscription(TwistStamped, self.cmd_topic, self.on_cmd, qos)
        imu_sub = Subscriber(self, Imu, self.imu_topic, qos_profile=qos)
        joint_sub = Subscriber(self, JointState, self.joint_topic, qos_profile=qos)
        self.sync = ApproximateTimeSynchronizer(
            [imu_sub, joint_sub], queue_size=30, slop=slop)
        self.sync.registerCallback(self.on_sensors)
        self.get_logger().info(
            f'EKF odometry listening to {self.imu_topic} and {self.joint_topic}, '
            f'publishing {self.odom_topic}')

    def on_cmd(self, msg: TwistStamped) -> None:
        self.cmd[0] = msg.twist.linear.x
        self.cmd[1] = msg.twist.angular.z
        stamp = stamp_to_sec(msg.header.stamp)
        now = stamp_to_sec(self.get_clock().now().to_msg())
        # Steering tools sometimes stamp wall time while the sim clock is running.
        if abs(now - stamp) < 5.0:
            self.cmd_time = stamp
        else:
            self.cmd_time = now
            self.get_logger().warning(
                'cmd_vel stamp is not on the node clock; timing out from receipt time',
                throttle_duration_sec=5.0)

    def command_at(self, stamp: float) -> np.ndarray:
        if self.cmd_time is None or stamp - self.cmd_time > self.cmd_timeout:
            return np.zeros(2)
        return self.cmd.copy()

    def process_noise(self, dt: float) -> np.ndarray:
        return np.diag([
            (0.02 * dt) ** 2,
            (0.02 * dt) ** 2,
            (0.02 * dt) ** 2,
            (0.05 ** 2) * dt,
            (0.10 ** 2) * dt,
        ])

    def on_sensors(self, imu: Imu, joints: JointState) -> None:
        wheels = self.wheel_rates(joints)
        if wheels is None:
            return
        omega_right, omega_left = wheels
        stamp = max(stamp_to_sec(imu.header.stamp), stamp_to_sec(joints.header.stamp))
        measurement = np.array([omega_right, omega_left, imu.angular_velocity.z])
        gyro_var = float(imu.angular_velocity_covariance[8])
        if gyro_var < self.gyro_variance_floor:
            gyro_var = self.gyro_variance_floor
        meas_noise = np.diag([self.encoder_variance, self.encoder_variance, gyro_var])

        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if dt > 1.0:
                self.get_logger().warning(f'Sensor gap of {dt:.3f}s; skipping pose integration')
            elif dt > 1e-4:
                command = self.command_at(stamp)
                predicted, jacobian = predict(
                    self.state, command, dt,
                    self.gain_v, self.gain_w, self.tau_v, self.tau_w)
                self.state = predicted
                predicted_cov = jacobian @ self.covariance @ jacobian.T + self.process_noise(dt)
                self.covariance = 0.5 * (predicted_cov + predicted_cov.T)
        self.last_stamp = stamp

        self.state, self.covariance = update(
            self.state, self.covariance, measurement, self.meas_matrix, meas_noise)
        self.state[0] = wrap_angle(self.state[0])
        sensor_stamp = imu.header.stamp
        if stamp_to_sec(joints.header.stamp) > stamp_to_sec(imu.header.stamp):
            sensor_stamp = joints.header.stamp
        self.publish(sensor_stamp)
        self.update_count += 1
        if self.update_count % 200 == 0:
            self.get_logger().info(
                f'x={self.state[1]:.3f} y={self.state[2]:.3f} '
                f'yaw={self.state[0]:.3f} v={self.state[3]:.3f} w={self.state[4]:.3f}')

    def wheel_rates(self, joints: JointState):
        try:
            left = joints.name.index(self.left_joint)
            right = joints.name.index(self.right_joint)
        except ValueError:
            self.get_logger().warning(
                f'Wheel joints not in {list(joints.name)}', throttle_duration_sec=5.0)
            return None
        if len(joints.velocity) <= max(left, right):
            return None
        return float(joints.velocity[right]), float(joints.velocity[left])

    def publish(self, stamp) -> None:
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = float(self.state[1])
        msg.pose.pose.position.y = float(self.state[2])
        qx, qy, qz, qw = yaw_to_quaternion(self.state[0])
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance = pack_pose_covariance(self.covariance)
        msg.twist.twist.linear.x = float(self.state[3])
        msg.twist.twist.angular.z = float(self.state[4])
        msg.twist.covariance = pack_twist_covariance(self.covariance)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = EkfOdom()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
