"""Prevent mixed binaries, settings and sources on batch resume."""

import hashlib
import json
from pathlib import Path
import subprocess
from xml.etree import ElementTree


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def bind(path, value):
    if path.exists():
        if json.loads(path.read_text()) != value:
            raise ValueError(
                f"Frozen input changed: {path}. Use a new batch directory."
            )
    else:
        tmp = path.with_suffix(".partial")
        tmp.write_text(json.dumps(value, sort_keys=True, indent=2))
        tmp.replace(path)


def fingerprint(base):
    from ament_index_python.packages import (
        get_package_share_directory,
        get_package_prefix,
    )

    names = "nav2_bringup nav2_minimal_tb3_sim nav2_amcl nav2_controller nav2_costmap_2d nav2_bt_navigator ros_gz_bridge ros_gz_sim rclcpp rclpy".split()
    versions = {
        n: ElementTree.parse(
            Path(get_package_share_directory(n)) / "package.xml"
        ).findtext("version")
        for n in names
    }
    lib = Path(get_package_prefix("nav_task")) / "lib/nav_task"
    paths = [Path("run"), lib / "task_manager", lib / "gateway"]
    for folder in ["tools", "src"]:
        paths.extend(
            p
            for p in Path(folder).rglob("*")
            if p.is_file() and "__pycache__" not in p.parts
        )
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    diff = subprocess.check_output(
        ["git", "diff", "HEAD", "--", "src", "tools", "run"], text=True
    )
    value = dict(
        commit=commit,
        diff=diff,
        versions=versions,
        files={
            str(p.relative_to(Path.cwd()) if p.is_absolute() else p): digest(p)
            for p in paths
        },
    )
    bind(base / "build.json", value)
    return commit, digest(base / "build.json")
