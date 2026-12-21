"""Check both startup validators without launching any simulator."""

from pathlib import Path
import subprocess

import pytest
from ament_index_python.packages import get_package_prefix


@pytest.mark.parametrize("node", ["gateway", "task_manager"])
@pytest.mark.parametrize("begin,end", [(-1.0, 1.0), (2.0, 2.0), (4.0, 3.0)])
def test_invalid_blackout(node, begin, end, tmp_path):
    exe = Path(get_package_prefix("nav_task")) / "lib/nav_task" / node
    command = [
        exe,
        "--ros-args",
        "-p",
        f"dir:={tmp_path}",
        "-p",
        "fault:=true",
        "-p",
        f"blackout_start_s:={begin}",
        "-p",
        f"blackout_end_s:={end}",
    ]
    result = subprocess.run(
        command,
        timeout=6,
        capture_output=True,
        text=True,
    )
    assert result.returncode == 2
    assert "blackout_start_s < blackout_end_s" in result.stderr
    assert not (tmp_path / "events.jsonl").exists()
    assert not (tmp_path / "scans.csv").exists()
