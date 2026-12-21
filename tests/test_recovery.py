"""Isolated recovery experiment (max_retries=1) via launch_testing."""

import json
import os
from pathlib import Path
from threading import Thread
import time
import tempfile
import unittest

from geometry_msgs.msg import PoseWithCovarianceStamped
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
from nav2_msgs.action import NavigateToPose
from nav_interfaces.srv import Task
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan

TEST_DIR = tempfile.mkdtemp(dir=os.environ.get("TMPDIR", "/tmp"))


def generate_test_description():
    return LaunchDescription(
        [
            Node(
                package="nav_task",
                executable="task_manager",
                parameters=[dict(dir=TEST_DIR, max_retries=1, executor="multi2")],
            ),
            Node(
                package="nav_task",
                executable="gateway",
                parameters=[dict(dir=TEST_DIR, fault_mode="passthrough")],
            ),
            ReadyToTest(),
        ]
    )


class RecoveryContract(unittest.TestCase):
    def test_retry_once_and_stop(self):
        rclpy.init()
        n = rclpy.create_node("mock_nav_recovery")
        group = ReentrantCallbackGroup()
        counts = {}

        def execute(h):
            x = h.request.pose.pose.position.x
            counts[x] = counts.get(x, 0) + 1
            if x == 1.0:
                if counts[x] == 1:
                    h.abort()
                else:
                    h.succeed()
            elif x == 2.0:
                h.abort()
            else:
                h.succeed()
            return NavigateToPose.Result()

        server = ActionServer(
            n,
            NavigateToPose,
            "navigate_to_pose",
            execute,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda r: CancelResponse.ACCEPT,
            callback_group=group,
        )
        raw = n.create_publisher(LaserScan, "/scan_raw", 10)
        od = n.create_publisher(Odometry, "/odom", 10)
        amcl = n.create_publisher(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        def sensors():
            t = n.get_clock().now().to_msg()
            a = LaserScan()
            a.header.stamp = t
            a.header.frame_id = "base_scan"
            a.ranges = [1.0, 2.0]
            raw.publish(a)
            o = Odometry()
            o.header.stamp = t
            od.publish(o)
            p = PoseWithCovarianceStamped()
            p.header.frame_id = "map"
            amcl.publish(p)

        n.create_timer(0.05, sensors)
        clients = {
            k: n.create_client(Task, "/tasks/" + k)
            for k in ("query", "submit", "cancel", "resume")
        }
        ex = MultiThreadedExecutor(num_threads=3)
        ex.add_node(n)
        thread = Thread(target=ex.spin, daemon=True)
        thread.start()
        session = ""

        def call(k="query", id="", x=1.0, limit=20.0):
            c = clients[k]
            self.assertTrue(c.wait_for_service(timeout_sec=6))
            req = Task.Request(
                session_id=session,
                task_id=id,
                map_id="aisle",
                frame_id="map",
                x=float(x),
                timeout_s=limit,
            )
            return c.call(req, timeout_sec=3)

        def wait(state, id=""):
            for _ in range(170):
                r = call("query", id)
                if r.state == state:
                    return r
                time.sleep(0.05)
            self.fail(str(r))

        try:
            session = wait("READY").session_id
            # Case 1: first ABORTED -> retry once -> SUCCEEDED
            call("submit", "recover_ok", 1.0)
            res = wait("FINISHED", "recover_ok")
            self.assertEqual(res.result, "SUCCEEDED")
            self.assertEqual(counts.get(1.0), 2)

            # Case 2: ABORTED twice -> stop retrying, FINISHED ABORTED, queue PAUSED
            call("submit", "recover_fail", 2.0)
            res2 = wait("FINISHED", "recover_fail")
            self.assertEqual(res2.result, "ABORTED")
            self.assertEqual(res2.reason, "ABORTED")
            self.assertEqual(counts.get(2.0), 2)
            self.assertEqual(wait("PAUSED").state, "PAUSED")

            events = [
                json.loads(line)
                for line in Path(TEST_DIR, "events.jsonl").read_text().splitlines()
            ]
            ok_events = [e for e in events if e["id"] == "recover_ok"]
            self.assertTrue(any(e["state"] == "RETRYING" for e in ok_events))
            self.assertEqual(
                sorted({e["goal_index"] for e in ok_events}), [1, 2]
            )
            self.assertEqual(
                len({e["uuid"] for e in ok_events if e["uuid"]}), 2
            )
            fail_events = [e for e in events if e["id"] == "recover_fail"]
            self.assertEqual(
                sum(1 for e in fail_events if e["state"] == "RETRYING"), 1
            )
            self.assertEqual(
                fail_events[-1]["first_result"], "ABORTED"
            )
        finally:
            ex.shutdown()
            thread.join(3)
            server.destroy()
            n.destroy_node()
            rclpy.shutdown()
