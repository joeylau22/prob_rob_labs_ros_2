"""Drive away from the landmarks, then back toward cyan, and log the errors."""

import csv

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import Float64

OUT = '/home/joeylau22/Documents/ProbRob_Lab/Reports/6/assignment4_errors.csv'

# (end_time_s, linear, angular). Turn 180 deg, drive blind, turn back, approach.
PHASES = [
    (2.0, 0.0, 0.0),
    (7.2, 0.0, 0.6),
    (26.0, 0.22, 0.0),
    (31.2, 0.0, 0.6),
    (50.0, 0.22, 0.0),
    (52.0, 0.0, 0.0),
]


def command(elapsed):
    for end, linear, angular in PHASES:
        if elapsed < end:
            return linear, angular
    return None


class DriveAndRecord(Node):

    def __init__(self):
        super().__init__('lab6_drive')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.latest = {}
        topics = {
            'ekf_x': '/ekf_error/x',
            'ekf_y': '/ekf_error/y',
            'ekf_yaw': '/ekf_error/yaw',
            'ekf_distance': '/ekf_error/distance',
            'odom_x': '/odom_error/x',
            'odom_y': '/odom_error/y',
            'odom_yaw': '/odom_error/yaw',
            'odom_distance': '/odom_error/distance',
        }
        for key, topic in topics.items():
            self.create_subscription(
                Float64, topic, lambda msg, key=key: self.latest.__setitem__(key, msg.data), 10)
        self.rows = []
        self.started = None
        self.create_timer(0.05, self.tick)

    def tick(self):
        now = self.get_clock().now()
        if self.started is None:
            if len(self.latest) < 8:
                return
            self.started = now
        elapsed = (now - self.started).nanoseconds * 1e-9
        cmd = command(elapsed)
        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_footprint'
        if cmd is None:
            self.pub.publish(msg)
            self.write()
            rclpy.shutdown()
            return
        msg.twist.linear.x = cmd[0]
        msg.twist.angular.z = cmd[1]
        self.pub.publish(msg)
        if len(self.latest) == 8 and int(elapsed * 20) != int((elapsed - 0.05) * 20):
            self.rows.append([f'{elapsed:.3f}', *[f'{self.latest[k]:.6f}' for k in (
                'ekf_x', 'ekf_y', 'ekf_yaw', 'ekf_distance',
                'odom_x', 'odom_y', 'odom_yaw', 'odom_distance')]])

    def write(self):
        with open(OUT, 'w', newline='') as handle:
            writer = csv.writer(handle)
            writer.writerow([
                't', 'ekf_x', 'ekf_y', 'ekf_yaw', 'ekf_distance',
                'odom_x', 'odom_y', 'odom_yaw', 'odom_distance'])
            writer.writerows(self.rows)
        self.get_logger().info(f'Wrote {len(self.rows)} samples to {OUT}')


def main():
    rclpy.init()
    node = DriveAndRecord()
    try:
        rclpy.spin(node)
    except Exception:
        node.write()
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
