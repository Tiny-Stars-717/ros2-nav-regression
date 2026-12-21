"""Publish local regression evidence and slow-case diagnostics without raw logs."""

from pathlib import Path
import json
import pandas as pd


def rows(root):
    return pd.DataFrame(
        [json.loads(p.read_text()) for p in sorted(root.glob("*/*/result.json"))]
    )


def main():
    dst = Path("reports/m3")
    base = Path("runs/m3")
    data = pd.read_csv(dst / "episodes.csv")
    baseline = data.set_index("run_id")
    regression = rows(base / "release")
    subset = regression[regression.valid].copy()
    assert len(subset) == 8 and set(subset.run_id) == set(data[data.seed == 100].run_id)
    assert subset.commit.eq(data.commit.iloc[0]).all()
    for r in subset.itertuples():
        prior = baseline.loc[r.run_id]
        assert (
            prior.config_hash == r.config_hash
            and prior.map_hash == r.map_hash
            and prior.world_hash == r.world_hash
        )
    regression["baseline_status"] = regression.run_id.map(baseline.status)
    regression.to_csv(dst / "release.csv", index=False)
    repeated = rows(base / "repeat")
    ids = json.loads((base / "regressions.json").read_text())
    if ids:
        assert repeated.valid.sum() == 3 * len(ids)
        repeated.to_csv(dst / "repeat.csv", index=False)
    out = []
    for r in data.itertuples():
        d = base / "formal" / r.run_id / str(r.attempt)
        log = (d / "nav.log").read_text()
        progress = log.count("Failed to make progress")
        if r.sim_s > 20 or r.status != "success" or progress:
            out.append(
                dict(
                    run_id=r.run_id,
                    status=r.status,
                    reason=r.reason,
                    sim_s=r.sim_s,
                    goal_error_m=r.goal_error_m,
                    yaw_error_deg=r.yaw_error_deg,
                    progress_failures=progress,
                    planner_aborts=log.count(
                        "[compute_path_to_pose] [ActionServer] Aborting handle"
                    ),
                    controller_aborts=log.count(
                        "[follow_path] [ActionServer] Aborting handle"
                    ),
                )
            )
    pd.DataFrame(out).to_csv(dst / "diagnostics.csv", index=False)
    print("Regression", subset.status.value_counts().to_dict(), "repeated", ids)
    print(data.groupby("scenario").sim_s.agg(["min", "median", "max"]))
    print(data.recovery.value_counts(), data.resume_s.describe())


if __name__ == "__main__":
    main()
