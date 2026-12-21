"""A frozen ROS clock must not release delayed frames on wall time."""

import tempfile
import time
import unittest
from pathlib import Path
import rclpy
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock

folder = Path(tempfile.mkdtemp())


def generate_test_description():
    return LaunchDescription(
        [
            Node(
                package="nav_task",
                executable="gateway",
                parameters=[
                    dict(
                        dir=str(folder),
                        fault_mode="delay",
                        delay_ms=200.0,
                        queue_capacity=2,
                        use_sim_time=True,
                    )
                ],
            ),
            ReadyToTest(),
        ]
    )


class Delay(unittest.TestCase):
    def test_virtual(self):
        rclpy.init()
        n = rclpy.create_node("virtual_time_check")
        raw = n.create_publisher(LaserScan, "/scan_raw", 10)
        clock = n.create_publisher(Clock, "/clock", 10)
        rx = []
        n.create_subscription(LaserScan, "/scan", rx.append, 10)

        def advance(ns, duration):
            msg = Clock()
            msg.clock.sec = 10
            msg.clock.nanosec = ns
            end = time.monotonic() + duration
            while time.monotonic() < end:
                clock.publish(msg)
                rclpy.spin_once(n, timeout_sec=0.02)

        try:
            for _ in range(60):
                advance(0, 0.1)
                if (
                    clock.get_subscription_count()
                    and raw.get_subscription_count()
                    and n.count_publishers("/scan")
                ):
                    break
            advance(0, 0.3)
            for i in range(3):
                raw.publish(LaserScan(ranges=[float(i)]))
                advance(0, 0.06)
            advance(199000000, 0.3)
            self.assertEqual(rx, [])
            advance(201000000, 0.25)
            self.assertEqual([m.ranges[0] for m in rx], [0.0, 1.0])
            self.assertEqual((folder / "scans.csv").read_text().count("overflow"), 1)
        finally:
            n.destroy_node()
            rclpy.shutdown()
