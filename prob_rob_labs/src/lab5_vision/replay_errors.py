#!/usr/bin/env python3
"""Replay saved Gazebo error samples into ROS topics for rqt_plot inspection."""

import argparse
import csv
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('csv_path', type=Path)
    parser.add_argument('--start', type=float, default=800.0)
    parser.add_argument('--duration', type=float, default=20.0)
    parser.add_argument('--loops', type=int, default=2)
    args = parser.parse_args()
    with args.csv_path.open(newline='') as stream:
        rows = [row for row in csv.DictReader(stream)
                if args.start <= float(row['stamp_s']) < args.start + args.duration]
    if len(rows) < 30:
        raise ValueError('Too few recorded samples in selected interval')

    rclpy.init()
    node = Node('lab5_error_csv_replay')
    base = '/lab5_replay'
    distance_pub = node.create_publisher(Float64, base+'/distance_error_m', 10)
    bearing_pub = node.create_publisher(Float64, base+'/bearing_error_rad', 10)
    try:
        for loop in range(args.loops):
            start_wall = time.monotonic()
            start_recorded = float(rows[0]['stamp_s'])
            for row in rows:
                target = start_wall + float(row['stamp_s']) - start_recorded
                time.sleep(max(0.0, target - time.monotonic()))
                distance_pub.publish(Float64(data=float(row['distance_error_m'])))
                bearing_pub.publish(Float64(data=float(row['bearing_error_rad'])))
            node.get_logger().info(f'Completed replay {loop+1}/{args.loops}')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
