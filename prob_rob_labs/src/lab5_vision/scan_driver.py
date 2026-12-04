#!/usr/bin/env python3
"""Gazebo-only Lab 5 scan: sample cyan over distance and camera bearing."""

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node

from vision_geometry import wrapped_angle


def clamp(v, limit):
    return max(-limit, min(limit, v))


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Scan(Node):
    def __init__(self):
        super().__init__('lab5_scan_driver')
        self.pose = None
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(PoseStamped, '/tb3/ground_truth/pose',
                                 self.on_pose, 10)
        self.timer = self.create_timer(.05, self.tick)
        mode = self.declare_parameter('scan_mode', 'full').value
        # Robot starts near x=-1.5 facing +x. Stay on y=0 and outside the
        # cylinder; rotate through the usable camera field at each distance.
        if mode == 'close':
            self.targets = [('drive', x) for x in (-1.5, -1.0, -.8, -.6)]
        elif mode == 'full':
            self.targets = []
            for x in (-1.25, -2.0, -3.5, -5.0, -7.0, -9.5):
                self.targets += [('drive', x), ('turn', -.42),
                                 ('turn', .42), ('turn', 0.0)]
        else:
            raise ValueError('scan_mode must be full or close')
        self.index = 0
        self.reached_since = None
        self.started = time.monotonic()
        self.done = False

    def on_pose(self, msg):
        self.pose = msg.pose

    def tick(self):
        if self.done or self.pose is None:
            return
        if time.monotonic() - self.started > 360:
            self.get_logger().error('Scan timed out')
            self.stop()
            return
        kind, target = self.targets[self.index]
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'base_footprint'
        if kind == 'drive':
            error = target - self.pose.position.x
            command.twist.linear.x = clamp(.8*error, .17)
            reached = abs(error) < .04
        else:
            error = wrapped_angle(target - yaw(self.pose.orientation))
            command.twist.angular.z = clamp(1.2*error, .30)
            reached = abs(error) < .025
        self.pub.publish(command)
        if reached:
            if self.reached_since is None:
                self.reached_since = time.monotonic()
            if time.monotonic() - self.reached_since > .8:
                self.get_logger().info(f'{kind} target {target:.2f} reached; '
                                       f'x={self.pose.position.x:.2f}, '
                                       f'yaw={yaw(self.pose.orientation):.2f}')
                self.index += 1
                self.reached_since = None
                if self.index == len(self.targets):
                    self.stop()
        else:
            self.reached_since = None

    def stop(self):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(command)
        self.done = True


def main():
    rclpy.init()
    node = Scan()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
