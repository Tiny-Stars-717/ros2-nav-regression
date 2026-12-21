"""Recompute timing, completeness and truth checks from the isolated benchmark."""

from pathlib import Path
import sys
import pandas as pd
import numpy as np
from perf_summary import compute_trial_metrics


def validate(root, csv):
    d = pd.read_csv(csv)
    assert len(d) == 20 and d.valid.all() and d.external_nav2.eq("external_idle").all()
    assert (
        d.groupby(["executor", "rate"])
        .replicate.apply(lambda g: sorted(g) == [1, 2, 3, 4, 5])
        .all()
    )
    for r in d.itertuples():
        path = root / f"{r.executor}_{r.rate:.0f}x_r{r.replicate}"
        frames = [
            pd.read_csv(path / f)
            for f in ["replay_index.csv", "perf_ingress.csv", "perf_rx.csv"]
        ]
        assert np.array_equal(frames[0].frame_id, np.arange(3000))
        assert np.array_equal(
            frames[0].stamp_sec * 10**9 + frames[0].stamp_nsec,
            100 * 10**9 + np.arange(3000) * 20000000,
        )
        for k, v in compute_trial_metrics(*frames).items():
            if k != "reason":
                assert np.isclose(v, getattr(r, k)), (path, k, v)
        check = pd.read_csv(path / "truth_check.csv").iloc[0]
        assert (
            check.frames == r.truth_frames == 1800 and abs(check.path_m - 1.799) < 1e-7
        )
        assert (
            abs(check.path_m - r.truth_path_m) < 1e-7
            and r.cpu_pct > 0
            and r.peak_rss_mib > 0
        )
    print(
        "Matched",
        d.matched_count.sum(),
        "of",
        d.input_count.sum(),
        "duplicates",
        d.duplicate_count.sum(),
        "truth samples",
        d.truth_frames.sum(),
    )


if __name__ == "__main__":
    validate(
        Path(".runtime/perf2"),
        Path(sys.argv[1] if len(sys.argv) > 1 else "reports/perf_executor.csv"),
    )
