"""Custom blackout with an unrelated queued cancellation."""

import tempfile
import time
import unittest
import rclpy
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def generate_test_description():
    return LaunchDescription(
        [
            Node(
                package="nav_task",
                executable="gateway",
                parameters=[
                    dict(
                        dir=tempfile.mkdtemp(),
                        fault=True,
                        blackout_start_s=1.0,
                        blackout_end_s=1.8,
                    )
                ],
            ),
            ReadyToTest(),
        ]
    )


class Gap(unittest.TestCase):
    def test_window(self):
        rclpy.init()
        n = rclpy.create_node("blackout_check")
        raw = n.create_publisher(LaserScan, "/scan_raw", 10)
        events = n.create_publisher(String, "/tasks/events", 50)
        received = []
        n.create_subscription(LaserScan, "/scan", received.append, 10)

        def spin(duration):
            end = time.monotonic() + duration
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.005)

        try:
            for _ in range(80):
                raw.publish(LaserScan())
                spin(0.05)
                if received and events.get_subscription_count() >= 2:
                    break
            self.assertTrue(received)
            self.assertGreaterEqual(events.get_subscription_count(), 2)
            events.publish(String(data="session active ACTIVE 10 0 0 0"))
            events.publish(String(data="session other FINISHED 10.5 0 0 0"))
            spin(0.1)
            received.clear()
            frames = []
            for i in range(26):
                m = LaserScan()
                m.header.stamp.sec = 10 + i // 5
                m.header.stamp.nanosec = (i % 5) * 200000000
                m.header.frame_id = "base_scan"
                m.ranges = [float(i)]
                raw.publish(m)
                frames.append(m)
                spin(0.02)
            spin(0.2)
            self.assertEqual(received, frames[:5] + frames[9:])
        finally:
            n.destroy_node()
            rclpy.shutdown()
