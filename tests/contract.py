"""ROS graph contract test. No simulation, no access to Gazebo truth."""

import os
import time
import unittest
import tempfile
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_testing.actions import ReadyToTest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_interfaces.srv import Task
from threading import Thread, Event
from rosgraph_msgs.msg import Clock


def generate_test_description():
    d = tempfile.mkdtemp(dir=os.environ["TMPDIR"])
    return LaunchDescription(
        [
            Node(
                package="nav_task",
                executable=x,
                parameters=[
                    dict(dir=d, use_sim_time=True, map_id="door")
                    if x == "task_manager"
                    else dict(dir=d, use_sim_time=True)
                ],
            )
            for x in ["task_manager", "gateway"]
        ]
        + [ReadyToTest()]
    )


class Contract(unittest.TestCase):
    def test_transitions(self):
        rclpy.init()
        n = rclpy.create_node("mock_nav")
        group = ReentrantCallbackGroup()
        release = Event()

        freeze = Event()
        clock = n.create_publisher(Clock, "/clock", 10)

        def allowed(goal):
            if goal.pose.pose.position.x == 5:
                time.sleep(5.3)
            return (
                GoalResponse.REJECT
                if goal.pose.pose.position.x == 2
                else GoalResponse.ACCEPT
            )

        def execute(h):
            x = h.request.pose.pose.position.x
            if x in (3, 5, 6):
                for _ in range(1000):
                    if h.is_cancel_requested:
                        break
                    time.sleep(0.02)
                h.canceled()
            elif x == 4:
                release.wait(12)
                h.succeed()
            else:
                h.succeed()
            return NavigateToPose.Result()

        server = ActionServer(
            n,
            NavigateToPose,
            "navigate_to_pose",
            execute,
            goal_callback=allowed,
            cancel_callback=lambda req: CancelResponse.ACCEPT,
            callback_group=group,
        )
        raw = n.create_publisher(LaserScan, "/scan_raw", 10)
        od = n.create_publisher(Odometry, "/odom", 10)
        amcl = n.create_publisher(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        sent = {}
        rx = []
        n.create_subscription(LaserScan, "/scan", rx.append, 10)

        def sensors():
            t = n.get_clock().now().to_msg()
            if not freeze.is_set():
                clock.publish(Clock(clock=t))
            a = LaserScan()
            a.header.stamp = t
            a.header.frame_id = "base_scan"
            a.ranges = [1.0, 2.0]
            sent[(t.sec, t.nanosec)] = a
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

        def call(k="query", id="", x=1.0, limit=20.0, sid=None, map_id="door"):
            c = clients[k]
            self.assertTrue(c.wait_for_service(timeout_sec=6))
            req = Task.Request(
                session_id=sid if sid is not None else session,
                task_id=id,
                map_id=map_id,
                frame_id="map",
                x=float(x),
                timeout_s=limit,
            )
            return c.call(req, timeout_sec=3)

        def wait(state, id=""):
            for _ in range(430):
                r = call("query", id)
                if r.state == state:
                    return r
                time.sleep(0.05)
            self.fail(str(r))

        def resume_when_healthy():
            # A terminal action result and the next healthy sensor tick are
            # independent events. Never retry through isolation or a new session.
            deadline = time.monotonic() + 6.0
            while True:
                snapshot = call()
                self.assertEqual(snapshot.session_id, session)
                self.assertEqual(snapshot.state, "PAUSED")
                reply = call("resume")
                if reply.code == "OK":
                    self.assertEqual(reply.state, "READY")
                    return
                self.assertEqual(reply.code, "BLOCKED")
                if time.monotonic() >= deadline:
                    self.fail(f"Still blocked after health deadline: {snapshot}")
                time.sleep(0.05)

        try:
            session = wait("READY").session_id
            self.assertTrue(rx)
            for m in list(rx):
                self.assertEqual(m, sent[(m.header.stamp.sec, m.header.stamp.nanosec)])
            self.assertEqual(call("submit", "old", sid="old").code, "STALE_SESSION")
            self.assertEqual(call("submit", "wrong", map_id="aisle").code, "INVALID")
            self.assertEqual(call("query", "wrong").code, "NOT_FOUND")
            self.assertEqual(call("submit", "ok").code, "OK")
            self.assertEqual(wait("FINISHED", "ok").result, "SUCCEEDED")
            call("submit", "rejected", 2)
            self.assertEqual(wait("FINISHED", "rejected").reason, "REJECTED")
            resume_when_healthy()
            call("submit", "timeout", 3, 0.35)
            self.assertEqual(wait("FINISHED", "timeout").reason, "TIMEOUT")
            resume_when_healthy()
            call("submit", "late", 5)
            self.assertEqual(wait("FINISHED", "late").reason, "NO_RESPONSE")
            resume_when_healthy()
            call("submit", "clock", 6, 60.0)
            wait("ACTIVE", "clock")
            freeze.set()
            self.assertEqual(wait("FINISHED", "clock").reason, "CLOCK_STOP")
            freeze.clear()
            resume_when_healthy()
            call("submit", "stuck", 4)
            wait("ACTIVE", "stuck")
            call("submit", "next")
            call("submit", "withdraw")
            self.assertEqual(call("cancel", "withdraw").result, "CANCELED")
            call("cancel", "stuck")
            wait("ISOLATED")
            self.assertEqual(call("query", "stuck").result, "UNCONFIRMED")
            self.assertEqual(call("query", "next").state, "QUEUED")
            self.assertEqual(call("resume").code, "BLOCKED")
            release.set()
            time.sleep(0.3)
            self.assertEqual(call("query", "stuck").result, "UNCONFIRMED")
            self.assertEqual(call("query", "next").state, "QUEUED")
        finally:
            release.set()
            time.sleep(0.25)
            ex.shutdown()
            thread.join(3)
            server.destroy()
            n.destroy_node()
            rclpy.shutdown()
