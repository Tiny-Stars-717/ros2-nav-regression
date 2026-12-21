import os
import time
import json
import hashlib
from pathlib import Path
import numpy as np
from stack import stack
from world import map_for
from client import Client, rclpy


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def read(p):
    return np.atleast_1d(
        np.genfromtxt(p, delimiter=",", names=True, encoding="utf8", dtype=None)
    )


def execute(d, row, bag=True):
    d.mkdir(parents=True, exist_ok=False)
    (d / "input.json").write_text(json.dumps(row, sort_keys=True))
    before = time.monotonic()
    os.environ["ROS_DOMAIN_ID"] = str(21 + int(time.monotonic() * 1000) % 70)
    os.environ["GZ_PARTITION"] = "trial_" + os.environ["ROS_DOMAIN_ID"]
    with stack(
        d,
        x=row["x"],
        y=row["y"],
        radius=row["radius"],
        fault=row["scenario"] == "S4",
        scenario=row["scenario"],
        blackout_start_s=row.get("blackout_start_s", 3.0),
        blackout_end_s=row.get("blackout_end_s", 4.0),
        bag=bag,
    ):
        rclpy.init()
        c = Client(map_id=map_for(row["scenario"]))
        try:
            if row["scenario"] == "S3":
                from crossing import Crossing

                cart = Crossing(c.n, d, row)
            c.execute({row["run_id"]: (row["gx"], row["gy"])}, d)
        finally:
            if rclpy.ok():
                c.close()
            rclpy.try_shutdown()
    return time.monotonic() - before


if __name__ == "__main__":
    print(
        execute(
            Path("runs/preview2"),
            dict(
                x=-1.45,
                y=1.0,
                gx=1.45,
                gy=1.0,
                radius=0.56,
                scenario="S4",
                run_id="preview",
            ),
        )
    )
