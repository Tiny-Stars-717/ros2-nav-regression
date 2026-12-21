"""ROS 2 upper-level client. Ground truth never enters the control loop."""

import time
import json
import rclpy
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from nav_interfaces.srv import Task
from tf2_ros import Buffer, TransformListener


class IsolationError(RuntimeError):
    """Rebuild the complete simulation before accepting any more goals."""


class Client:
    def __init__(self, evaluate=True, map_id="aisle"):
        self.map_id = map_id
        self.evaluate = evaluate
        self.n = n = rclpy.create_node("operator_client")
        self.c = {
            k: n.create_client(Task, "/tasks/" + k)
            for k in ["query", "submit", "cancel", "resume"]
        }
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, n)
        self.pose = None
        n.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            lambda m: setattr(self, "pose", m.pose),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.life = n.create_client(GetState, "/bt_navigator/get_state")
        from nav2_msgs.srv import ManageLifecycleNodes

        self.managers = {
            name: n.create_client(
                ManageLifecycleNodes, f"/lifecycle_manager_{name}/manage_nodes"
            )
            for name in ("localization", "navigation")
        }
        self.started = []
        self.session = ""
        from rosgraph_msgs.msg import Clock

        self.prev_sample = None

        def sample(m):
            t = time.monotonic()
            sim = m.clock.sec + m.clock.nanosec / 1e9
            if self.prev_sample is None:
                self.prev_sample = (t, sim)
            if t - self.prev_sample[0] >= 5:
                if hasattr(self, "folder"):
                    with (self.folder / "rtf.csv").open("a") as f:
                        print(
                            t,
                            sim,
                            (sim - self.prev_sample[1]) / (t - self.prev_sample[0]),
                            sep=",",
                            file=f,
                        )
                self.prev_sample = t, sim

        n.create_subscription(Clock, "/clock", sample, 10)

    def spin(self, t):
        end = time.monotonic() + t
        while time.monotonic() < end:
            rclpy.spin_once(self.n, timeout_sec=0.04)

    def call(self, k, id="", x=0.0, y=0.0, yaw=0.0, limit=90.0):
        req = Task.Request(
            session_id=self.session,
            task_id=id,
            map_id=self.map_id,
            frame_id="map",
            x=float(x),
            y=float(y),
            yaw=float(yaw),
            timeout_s=float(limit),
        )
        f = self.c[k].call_async(req)
        rclpy.spin_until_future_complete(self.n, f, timeout_sec=3)
        if not f.done():
            raise TimeoutError(k)
        return f.result()

    def wait(self, d):
        self.folder = d
        start = time.monotonic()
        from nav2_msgs.srv import ManageLifecycleNodes as Life
        from lifecycle_msgs.srv import ChangeState

        # Wait for service discovery on all servers before asking lifecycle managers to activate.
        endpoints = [
            self.n.create_client(ChangeState, "/" + name + "/change_state")
            for name in "controller_server smoother_server planner_server route_server behavior_server velocity_smoother collision_monitor bt_navigator waypoint_follower docking_server amcl map_server".split()
        ]
        for ep in endpoints:
            if not ep.wait_for_service(
                timeout_sec=max(0.1, start + 45 - time.monotonic())
            ):
                raise TimeoutError(ep.srv_name)
        for c in self.managers.values():
            if not c.wait_for_service(timeout_sec=5):
                raise TimeoutError(c.srv_name)
        # A graph match can precede DDS request/reply readiness. Keep both
        # lifecycle clients alive from node creation through orderly shutdown.
        self.spin(0.6)
        for group, c in self.managers.items():
            f = c.call_async(Life.Request(command=0))
            rclpy.spin_until_future_complete(
                self.n, f, timeout_sec=min(25, max(0.1, start + 120 - time.monotonic()))
            )
            if not f.done() or not f.result().success:
                raise RuntimeError("startup " + group)
            self.started.append(group)
        while time.monotonic() - start < 120:
            self.spin(0.18)
            if (
                time.monotonic() - start > 12
                and "failed to send response" in (d / "nav.log").read_text()
            ):
                raise RuntimeError("lifecycle response lost during initialization")
            if (
                not self.c["query"].service_is_ready()
                or not self.life.service_is_ready()
            ):
                continue
            r = self.call("query")
            if (
                r.state != "READY"
                or not self.pose
                or not self.buf.can_transform("map", "base_link", Time())
            ):
                continue
            f = self.life.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self.n, f, timeout_sec=1)
            if not f.done() or f.result().current_state.id != 3:
                continue
            if max(self.pose.covariance[i] for i in [0, 7]) > 0.32:
                continue
            if self.n.count_publishers("/scan") != 1:
                raise RuntimeError("scan publisher count")
            if self.evaluate and (
                not all(
                    (d / k).exists() and (d / k).stat().st_size > 160
                    for k in ("trace.csv", "contact.csv", "scans.csv")
                )
                or self.n.count_subscribers("/tasks/events") < 2
            ):
                continue
            self.session = r.session_id
            (d / "ready.json").write_text(
                json.dumps(
                    dict(
                        session=self.session,
                        cov=list(self.pose.covariance),
                        x=self.pose.pose.position.x,
                        y=self.pose.pose.position.y,
                        wall=time.monotonic() - start,
                    )
                )
            )
            return
        raise TimeoutError("not ready")

    def execute(self, goals, d, demo=False):
        self.wait(d)
        for name, g in goals.items():
            r = self.call("submit", name, *g)
            assert r.code == "OK", r
        if demo:
            before = self.call("query", "B")
            r = self.call("submit", "B", *goals["B"])
            assert r.code == "DUPLICATE"
            assert r.sequence == before.sequence and r.ahead == before.ahead
            (d / "duplicate.txt").write_text(str(r))
        start = time.monotonic()
        for name in goals:
            canceled = False
            while time.monotonic() - start < 150:
                status = self.call("query", name)
                if status.state == "FINISHED":
                    print(name, status.result, status.reason, flush=True)
                    if status.result == "UNCONFIRMED":
                        raise IsolationError(str(status))
                    if len(goals) > 1 and status.reason not in ("", "OPERATOR"):
                        raise RuntimeError(str(status))
                    break
                if demo and name == "B" and status.state == "ACTIVE" and not canceled:
                    self.spin(1.1)
                    self.call("cancel", name)
                    canceled = True
                self.spin(0.1)
            else:
                raise TimeoutError(name)
        if not self.evaluate:
            return
        # Confirm the evaluator has covered the terminal timestamp.
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.spin(0.08)
            lines = (d / "trace.csv").read_text().splitlines()
            if len(lines) > 1 and float(lines[-1].split(",")[0]) >= status.updated:
                (d / "covered").write_text(str(status.updated))
                break
        else:
            raise RuntimeError("missing terminal trace")
        self.spin(0.25)

    def close(self):
        from nav2_msgs.srv import ManageLifecycleNodes as Life

        for group in reversed(self.started):
            c = self.managers[group]
            if c.wait_for_service(timeout_sec=1):
                f = c.call_async(Life.Request(command=4))
                rclpy.spin_until_future_complete(self.n, f, timeout_sec=4)
        self.n.destroy_node()
