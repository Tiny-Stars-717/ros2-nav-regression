"""Local launch regression with installed simulator assets and no child processes."""

import json
from pathlib import Path
import sys
from unittest.mock import patch
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from stack import stack


def test_scene_arguments(tmp_path):
    for scenario, stem in [("S2", "door"), ("S4", "aisle")]:
        d = tmp_path / scenario
        with patch("stack.sp.Popen") as launch:
            with stack(
                d,
                scenario=scenario,
                fault=scenario == "S4",
                blackout_start_s=1.5,
                blackout_end_s=2.3,
            ):
                commands = [call.args[0] for call in launch.call_args_list]
        assert json.loads((d / "settings.json").read_text())["map_id"] == stem
        assert (
            yaml.safe_load((d / f"{stem}.yaml").read_text())["image"] == stem + ".pgm"
        )
        assert (d / f"{stem}.pgm").exists()
        assert any(str(d / f"{stem}.sdf") in cmd for cmd in commands)
        assert any(f"map:={d}/{stem}.yaml" in cmd for cmd in commands)
        for node in ["gateway", "task_manager"]:
            cmd = next(cmd for cmd in commands if Path(cmd[0]).name == node)
            assert cmd[1] == "--ros-args"
            params = dict(
                v.split(":=", 1) for k, v in zip(cmd[2::2], cmd[3::2]) if k == "-p"
            )
            assert params["blackout_start_s"] == "1.5"
            assert params["blackout_end_s"] == "2.3"
            if node == "task_manager":
                assert params["map_id"] == stem
