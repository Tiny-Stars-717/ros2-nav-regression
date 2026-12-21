"""One fresh process tree per episode. Do not reuse navigation state."""

import os
import time
import subprocess as sp
import signal
from pathlib import Path
from world import scene, tb, map_for
import math
from contextlib import contextmanager
from exclusive import simulator_lease
from ament_index_python.packages import get_package_prefix


@contextmanager
def stack(*args, **kwargs):
    with simulator_lease(), _stack(*args, **kwargs) as processes:
        yield processes


@contextmanager
def _stack(
    d,
    mode="nav",
    fault=False,
    gui=False,
    bag=False,
    blackout_start_s=3.0,
    blackout_end_s=4.0,
    **kw,
):
    if not (0 <= blackout_start_s < blackout_end_s and math.isfinite(blackout_end_s)):
        raise ValueError("Expected finite 0 <= blackout_start_s < blackout_end_s")
    map_id = map_for(kw.get("scenario", "S1"))
    window_args = [
        "-p",
        f"blackout_start_s:={float(blackout_start_s)}",
        "-p",
        f"blackout_end_s:={float(blackout_end_s)}",
    ]
    d = Path(d).resolve()
    d.mkdir(parents=True, exist_ok=True)
    scene(d, gui=gui, **kw)
    from seal import digest, bind

    bind(
        d / "settings.json",
        dict(
            mode="formal" if (d / "input.json").exists() else mode,
            map_id=map_id,
            blackout_start_s=blackout_start_s,
            blackout_end_s=blackout_end_s,
            nav=digest(d / "nav.yaml"),
            world=digest(d / f"{map_id}.sdf"),
            map=digest(d / f"{map_id}.pgm"),
            fault="blackout" if fault else "passthrough",
            executor="single",
            max_retries=0,
            capacity=32,
        ),
    )
    processes = []

    def run(name, *args):
        with (d / (name + ".log")).open("wb") as log:
            p = sp.Popen(
                [str(a) for a in args],
                stdout=log,
                stderr=sp.STDOUT,
                process_group=0 if name == "nav" else None,
            )
        p.owns_group = name == "nav"
        processes.append(p)

    here = Path(get_package_prefix("nav_task")) / "lib/nav_task"
    ros_root = Path(os.environ.get("ROS_ROOT", "/opt/ros/jazzy"))
    ros = ros_root / "lib"
    sim = ["--ros-args", "-p", "use_sim_time:=true"]
    try:
        run(
            "gz",
            "gz",
            "sim",
            "-r",
            *([] if gui else ["-s", "--headless-rendering"]),
            d / f"{map_id}.sdf",
        )
        run(
            "bridge",
            ros / "ros_gz_bridge/parameter_bridge",
            "--ros-args",
            "-p",
            f"config_file:={d}/bridge.yaml",
        )
        run(
            "rsp",
            ros / "robot_state_publisher/robot_state_publisher",
            tb / "urdf/turtlebot3_waffle.urdf",
            *sim,
        )
        run(
            "gateway",
            here / "gateway",
            *sim,
            *window_args,
            "-p",
            f"dir:={d}",
            "-p",
            f"fault:={str(fault).lower()}",
        )
        if bag:
            run(
                "record",
                "ros2",
                "bag",
                "record",
                "-o",
                d / "bag",
                "/clock",
                "/tf",
                "/tf_static",
                "/odom",
                "/scan_raw",
                "/scan",
                "/cmd_vel",
                "/truth",
                "/bumper",
                "/tasks/events",
                "/evaluation/stop",
                *(
                    ["/cart/odom", "/cart/cmd_vel"]
                    if kw.get("scenario") == "S3"
                    else []
                ),
            )
        if mode == "nav":
            run(
                "nav",
                "ros2",
                "launch",
                "nav2_bringup",
                "bringup_launch.py",
                "use_composition:=False",
                "autostart:=False",
                "use_sim_time:=True",
                "map:=" + str(d / f"{map_id}.yaml"),
                "params_file:=" + str(d / "nav.yaml"),
            )
            run(
                "manager",
                here / "task_manager",
                *sim,
                *window_args,
                "-p",
                f"map_id:={map_id}",
                "-p",
                f"dir:={d}",
                "-p",
                f"fault:={str(fault).lower()}",
            )
        if gui and mode == "nav":
            run(
                "rviz",
                ros / "rviz2/rviz2",
                "-d",
                ros_root / "share/nav2_bringup/rviz/nav2_default_view.rviz",
                *sim,
            )
        if mode == "slam":
            run(
                "slam",
                "ros2",
                "launch",
                "slam_toolbox",
                "online_async_launch.py",
                "use_sim_time:=true",
            )
        yield processes
    finally:
        for p in reversed(processes):
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        end = time.monotonic() + 5
        for p in processes:
            try:
                p.wait(timeout=max(0.01, end - time.monotonic()))
            except sp.TimeoutExpired:
                p.kill()
                p.wait()
            if p.owns_group:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass


if __name__ == "__main__":
    with stack("runs/check", mode="nav"):
        time.sleep(18)
