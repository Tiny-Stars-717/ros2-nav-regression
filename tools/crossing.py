"""Open-loop crossing cart. Recorded pose never feeds commands or Nav2."""

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data


class Crossing:
    def __init__(self, n, d, row):
        self.row = row
        self.start = None
        self.last = -1.0
        self.out = d / "cart.csv"
        self.out.write_text("stamp,x,y\n")
        self.pub = n.create_publisher(Twist, "/cart/cmd_vel", 10)
        n.create_subscription(String, "/tasks/events", self.event, 50)
        n.create_subscription(Clock, "/clock", self.tick, qos_profile_sensor_data)
        n.create_subscription(Odometry, "/cart/odom", self.record, 100)

    def event(self, msg):
        _, key, state, t, *_ = msg.data.split()
        if state == "ACTIVE" and key == self.row["run_id"]:
            self.start = float(t) + self.row["trigger_s"]

    def tick(self, msg):
        if self.start is None:
            return
        t = msg.clock.sec + msg.clock.nanosec / 1e9 - self.start
        if t < 0 or t - self.last < 0.03:
            return
        self.last = t
        cmd = Twist()
        if t < self.row["duration_s"]:
            cmd.linear.y = self.row["cart_vy"]
        self.pub.publish(cmd)

    def record(self, msg):
        t = msg.header.stamp
        p = msg.pose.pose.position
        with self.out.open("a") as f:
            print(t.sec + t.nanosec / 1e9, p.x, p.y, sep=",", file=f)
