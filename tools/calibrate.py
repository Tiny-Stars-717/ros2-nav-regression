"""Commissioning drives independent of Nav2. Odometry only for route following."""

import math
import time
import sys
import subprocess as sp
import csv
from pathlib import Path
from stack import stack
import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


def drive(kind, i=0):
    hit = kind == "impact"
    route = kind == "slam"
    d = Path("runs") / f"{kind}{i}"
    x, y = (
        (-1.8, 1.05)
        if route
        else ((1.95 + i * 0.12, 0.0) if hit else (-1.5 + i * 0.8, 1.0))
    )
    with stack(d, mode=kind, x=x, y=y, bag=route):
        rclpy.init()
        n = rclpy.create_node("commission")
        p = n.create_publisher(Twist, "/cmd_vel", 10)
        od = []
        n.create_subscription(Odometry, "/odom", lambda m: od.append(m), 10)

        def spin(s):
            t = time.monotonic() + s
            while time.monotonic() < t:
                rclpy.spin_once(n, timeout_sec=0.05)

        spin(4 if route else 2)
        for _ in range(20):
            if od:
                break
            spin(0.5)
        assert od
        goals = (
            [(3.5, 0), (3.5, -2.1), (0, -2.1), (0, 0)]
            if route
            else [(1.2 if hit else 0.5, 0)]
        )
        start = time.monotonic()
        for gx, gy in goals:
            while time.monotonic() - start < (80 if route else 9):
                pose = od[-1].pose.pose
                dx, dy = gx - pose.position.x, gy - pose.position.y
                if math.hypot(dx, dy) < 0.07:
                    break
                err = math.remainder(
                    math.atan2(dy, dx)
                    - 2 * math.atan2(pose.orientation.z, pose.orientation.w),
                    math.tau,
                )
                v = Twist()
                v.angular.z = max(-0.8, min(0.8, 2 * err))
                if abs(err) < 0.3:
                    v.linear.x = min(0.36, math.hypot(dx, dy))
                p.publish(v)
                spin(0.065)
        p.publish(Twist())
        spin(1)
        if route:
            spin(5)
            sp.run(
                [
                    "/opt/ros/jazzy/lib/nav2_map_server/map_saver_cli",
                    "-f",
                    str(d / "slam"),
                    "--ros-args",
                    "-p",
                    "save_map_timeout:=10.0",
                ],
                timeout=18,
                check=True,
            )
        n.destroy_node()
        rclpy.shutdown()
    a = list(csv.DictReader(open(d / "trace.csv")))
    hits = list(csv.DictReader(open(d / "contact.csv")))
    print(kind, i, a[0], a[-1], len(hits), hits[:1], flush=True)


if __name__ == "__main__":
    for kind in sys.argv[1:]:
        for i in range(1 if kind == "slam" else 3):
            drive(kind, i)
