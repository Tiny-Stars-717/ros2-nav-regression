"""Full protocol, fresh trials only. B selected on the M1.2 development set."""

import argparse
from pathlib import Path
import json
import pandas as pd
from batch import batch, plan, bind


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "mode", choices=["pilot", "formal", "release", "smoke", "repeat"]
    )
    parser.add_argument("--root", type=Path, default=Path("runs/m3"))
    parser.add_argument("--limit", type=int, default=1000)
    a = parser.parse_args()
    root = a.root
    root.mkdir(parents=True, exist_ok=True)
    selected = json.loads(Path("reports/m1r/frozen.json").read_text())
    radius = selected["radius"]
    rows = list(plan(False, radius, True))
    if a.mode == "pilot":
        rows = [
            r
            for r in plan(True, radius, True)
            if r["scenario"] in ("S2", "S3") and r["seed"] < 2
        ]
    if a.mode == "release":
        rows = rows[:8]
    if a.mode == "smoke":
        rows = [rows[2], rows[4]]
    if a.mode == "repeat":

        def load(name):
            return {
                r["run_id"]: r
                for p in (root / name).glob("*/*/result.json")
                if (r := json.loads(p.read_text()))["valid"]
            }

        original, release = load("formal"), load("release")
        assert len(original) == 160 and len(release) == 8
        regressions = [
            k
            for k, r in release.items()
            if (r["contact"] and not original[k]["contact"])
            or (r["status"] == "failure" and original[k]["status"] == "success")
        ]
        bind(root / "regressions.json", regressions)
        rows = [
            dict(r, run_id=r["run_id"] + f"-repeat{i}")
            for r in rows
            if r["run_id"] in regressions
            for i in range(1, 4)
        ]
        if not rows:
            return
    if a.mode != "smoke":
        bind(root / "selection.json", selected)
    result = batch(root / a.mode, rows, a.limit)
    print(pd.DataFrame(result).groupby(["scenario", "status"]).size())
    if a.mode == "pilot" and len(result) == 8:
        assert all(
            any(v["status"] == "success" and v["scenario"] == s for v in result)
            for s in ("S2", "S3")
        )
        bind(
            root / "pilot.json",
            dict(estimate_s=sum(r["total_wall_s"] for r in result) * 24, valid=8),
        )


if __name__ == "__main__":
    main()
