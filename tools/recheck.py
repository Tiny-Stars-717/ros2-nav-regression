"""Post-freeze diagnosis only. Keep AMCL tolerance change outside A/B."""

import os
from pathlib import Path
from batch import collect, store
from stack import stack
from client import Client, rclpy
import time, json
import pandas as pd


def recheck():
    base = Path("runs") / f"diagnostic-{time.time_ns()}"
    base.mkdir()
    dest = base / "diagnostic.csv"
    results = pd.read_csv(dest).to_dict("records") if dest.exists() else []
    for seq in range(1, 4):
        row = next(
            v
            for v in json.loads(Path("reports/manifest.json").read_text())
            if v["run_id"] == "S4-100-A"
        )
        row.update(run_id=f"recheck-{seq}", variant="diagnostic")
        folder = base / row["run_id"]
        if any(q["run_id"] == row["run_id"] for q in results):
            continue
        if folder.exists():
            if (folder / "events.jsonl").stat().st_size:
                raise FileExistsError(folder)
            folder.rename(
                folder.with_name(folder.name + f"-startup-failed-{time.time_ns()}")
            )
        start = time.monotonic()
        os.environ["ROS_DOMAIN_ID"] = str(80 + seq)
        with stack(
            folder,
            x=row["x"],
            y=row["y"],
            fault=True,
            bag=True,
            legacy=True,
            tf_tolerance=1.4,
        ):
            store(folder / "input.json", dict(**row, tf_tolerance=1.4))
            rclpy.init()
            c = Client()
            try:
                c.execute({row["run_id"]: (row["gx"], row["gy"])}, folder)
            finally:
                if rclpy.ok():
                    c.close()
                rclpy.try_shutdown()
        record = collect(folder, row, time.monotonic() - start)
        results.append(dict(**record, tf_tolerance=1.4))
        pd.DataFrame(results).to_csv(dest, index=False)


if __name__ == "__main__":
    recheck()
