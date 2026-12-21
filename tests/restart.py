"""Kill the manager with an outstanding request while the action server is offline."""

import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_interfaces.srv import Task


def check():
    folder = Path(tempfile.mkdtemp(dir=os.environ["TMPDIR"]))
    exe = Path(get_package_prefix("nav_task")) / "lib/nav_task/task_manager"
    session = ""
    for run in range(2):
        proc = subprocess.Popen(
            [exe, "--ros-args", "-p", f"dir:={folder}", "-p", "capacity:=1"]
        )
        rclpy.init()
        n = rclpy.create_node("restart_test")

        def call(method="query", sid="", name=""):
            c = n.create_client(Task, "/tasks/" + method)
            assert c.wait_for_service(timeout_sec=5)
            f = c.call_async(
                Task.Request(
                    session_id=sid,
                    task_id=name,
                    map_id="aisle",
                    frame_id="map",
                    timeout_s=5.0,
                )
            )
            rclpy.spin_until_future_complete(n, f, timeout_sec=3)
            assert f.done()
            return f.result()

        try:
            status = call()
            if not run:
                assert status.state == "WAIT_READY"
                session = status.session_id
                assert call("submit", session, "pending").code == "OK"
                assert call("submit", session, "pending").code == "DUPLICATE"
                assert call("submit", session, "extra").code == "QUEUE_FULL"
            else:
                assert status.session_id != session and status.state == "ISOLATED"
                assert call("submit", session, "pending").code == "STALE_SESSION"
                assert call("submit", status.session_id, "new").code == "BLOCKED"
                events = list(
                    map(json.loads, (folder / "events.jsonl").read_text().splitlines())
                )
                assert events[-1]["reason"] == "INTERRUPTED"
                assert not any(v["state"] == "SENDING" for v in events)
                assert sum(v["state"] == "FINISHED" for v in events) == 1
        finally:
            proc.send_signal(signal.SIGINT if run else signal.SIGKILL)
            proc.wait(timeout=5)
            n.destroy_node()
            rclpy.shutdown()
    print("Offline restart, queue capacity and stale-session isolation passed")


if __name__ == "__main__":
    check()
