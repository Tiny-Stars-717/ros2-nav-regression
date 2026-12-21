"""End-to-end fault injection tests (random_drop, delay, noise)."""

import math
import os
import tempfile
import time
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
import rclpy
from sensor_msgs.msg import LaserScan

DROP_DIR = tempfile.mkdtemp(dir=os.environ.get("TMPDIR", "/tmp"))
DELAY_DIR = tempfile.mkdtemp(dir=os.environ.get("TMPDIR", "/tmp"))
NOISE_DIR = tempfile.mkdtemp(dir=os.environ.get("TMPDIR", "/tmp"))


def generate_test_description():
    return LaunchDescription(
        [
            Node(
                package="nav_task",
                executable="gateway",
                name="gw_drop",
                remappings=[
                    ("/scan_raw", "/t_drop/scan_raw"),
                    ("/scan", "/t_drop/scan"),
                ],
                parameters=[
                    dict(
                        dir=DROP_DIR,
                        fault_mode="random_drop",
                        drop_prob=0.5,
                        fault_seed=123,
                    )
                ],
            ),
            Node(
                package="nav_task",
                executable="gateway",
                name="gw_delay",
                remappings=[
                    ("/scan_raw", "/t_delay/scan_raw"),
                    ("/scan", "/t_delay/scan"),
                ],
                parameters=[
                    dict(
                        dir=DELAY_DIR,
                        fault_mode="delay",
                        delay_ms=150.0,
                        queue_capacity=16,
                    )
                ],
            ),
            Node(
                package="nav_task",
                executable="gateway",
                name="gw_noise",
                remappings=[
                    ("/scan_raw", "/t_noise/scan_raw"),
                    ("/scan", "/t_noise/scan"),
                ],
                parameters=[
                    dict(
                        dir=NOISE_DIR,
                        fault_mode="noise",
                        noise_sigma=0.4,
                        fault_seed=77,
                    )
                ],
            ),
            ReadyToTest(),
        ]
    )


class FaultInjectionTests(unittest.TestCase):
    def test_modes(self):
        rclpy.init()
        n = rclpy.create_node("fault_tester")
        rx = {"drop": [], "delay": [], "noise": []}
        pubs = {k: n.create_publisher(LaserScan, f"/t_{k}/scan_raw", 50) for k in rx}
        for k in rx:
            n.create_subscription(
                LaserScan,
                f"/t_{k}/scan",
                lambda m, key=k: (
                    ready.add(key)
                    if m.header.stamp.sec == 1
                    else rx[key].append((time.monotonic(), m))
                ),
                50,
            )

        ready = set()
        probe = LaserScan()
        probe.header.stamp.sec = 1
        deadline = time.monotonic() + 8
        while len(ready) < 3 and time.monotonic() < deadline:
            for key, pub in pubs.items():
                if key not in ready:
                    pub.publish(probe)
            until = time.monotonic() + 0.07
            while time.monotonic() < until:
                rclpy.spin_once(n, timeout_sec=0.01)
        self.assertEqual(ready, set(rx))
        until = time.monotonic() + 0.25
        while time.monotonic() < until:
            rclpy.spin_once(n, timeout_sec=0.01)

        send_times = {}
        for i in range(20):
            msg = LaserScan()
            msg.header.stamp.sec = 10
            msg.header.stamp.nanosec = i * 20_000_000
            msg.header.frame_id = "base_scan"
            msg.range_min = 0.1
            msg.range_max = 3.5
            msg.ranges = [1.5, 0.12, 3.48, float("nan"), float("inf"), 9.9]
            send_times[i] = time.monotonic()
            for p in pubs.values():
                p.publish(msg)
            end = time.monotonic() + 0.02
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.005)

        # Drain delayed messages
        drain = time.monotonic() + 0.5
        while time.monotonic() < drain:
            rclpy.spin_once(n, timeout_sec=0.01)

        try:
            # random_drop drops some but not all frames
            self.assertGreater(len(rx["drop"]), 0)
            self.assertLess(len(rx["drop"]), 20)

            # delay releases frames after >= 120ms (allowing minor timer jitter)
            self.assertEqual(len(rx["delay"]), 20)
            for t_rx, m in rx["delay"]:
                idx = m.header.stamp.nanosec // 20_000_000
                self.assertGreaterEqual(t_rx - send_times[idx], 0.12)

            # noise clips valid ranges and preserves NaN/Inf/out-of-range
            self.assertEqual(len(rx["noise"]), 20)
            changed = False
            for _, m in rx["noise"]:
                for val in m.ranges[:3]:
                    self.assertGreaterEqual(val, m.range_min - 1e-6)
                    self.assertLessEqual(val, m.range_max + 1e-6)
                if abs(m.ranges[0] - 1.5) > 1e-5:
                    changed = True
                self.assertTrue(math.isnan(m.ranges[3]))
                self.assertTrue(math.isinf(m.ranges[4]))
                self.assertAlmostEqual(m.ranges[5], 9.9, places=5)
            self.assertTrue(changed)
        finally:
            n.destroy_node()
            rclpy.shutdown()
