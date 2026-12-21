"""Replayable checks for complete releases, independent of simulator state."""

from pathlib import Path
import os
import json
import hashlib
import math
import numpy as np
import pandas as pd
from tools.reference import astar

root = Path(os.environ.get("NAV_REPORT", "reports/m3"))


def test_release():
    cases = json.loads((root / "manifest.json").read_text())
    assert len(cases) == 160
    attempts = pd.read_csv(root / "attempts.csv")
    data = pd.read_csv(root / "episodes.csv")
    assert len(data) == 160 and data.valid.all() and data.run_id.is_unique
    assert set(data.scenario) == {"S1", "S2", "S3", "S4"} and set(data.seed) == set(
        range(100, 120)
    )
    assert data.groupby(["scenario", "seed"]).variant.nunique().eq(2).sum() == 80
    assert not attempts.duplicated(["run_id", "attempt"]).any()
    assert (
        attempts.groupby("run_id").valid.sum().eq(1).all()
        and attempts.attempt.max() <= 3
    )
    assert attempts.commit.nunique() == attempts.build_hash.nunique() == 1
    assert attempts.manifest_hash.eq(
        hashlib.sha256((root / "manifest.json").read_bytes()).hexdigest()
    ).all()
    assert (
        data.map_hash.nunique() == 2
        and data[data.scenario == "S2"].door_width_m.eq(1.0).all()
    )
    assert (
        data.injection_ok.all()
        and data.loc[data.scenario == "S4", "scan_bag"].eq(0).all()
    )
    assert data[data.scenario != "S4"].drops.eq(0).all()
    assert set(data[data.variant == "A"].radius) == {0.7}
    assert set(data[data.variant == "B"].radius) == {
        json.loads(Path("reports/m1r/frozen.json").read_text())["radius"]
    }
    assert pd.read_csv(root / "missing.csv").empty
    for i in range(0, 160, 2):
        a, b = cases[i : i + 2]
        skip = {"variant", "radius", "run_id"}
        assert {k: v for k, v in a.items() if k not in skip} == {
            k: v for k, v in b.items() if k not in skip
        }
        assert a["variant"] != b["variant"]
    for r in data.itertuples():
        assert (
            abs(astar(root / (r.world + ".pgm"), r.x, r.y, r.gx, r.gy) - r.reference_m)
            < 1e-6
        )
        assert (r.status == "success") == bool(
            r.action_result == "SUCCEEDED"
            and pd.isna(r.business_reason)
            and not r.contact
            and not r.timeout
            and r.goal_error_m <= 0.25
            and r.yaw_error_deg <= 15
        )
    trace = pd.read_csv(root / "traces.csv")
    for key, part in trace.groupby("trace_id"):
        r = data[data.trace_id == key].iloc[0]
        t = np.r_[np.arange(r.start, r.end, 0.1), r.end]
        x, y, yaw = [
            np.interp(t, part.stamp, np.unwrap(part[k]) if k == "yaw" else part[k])
            for k in ["x", "y", "yaw"]
        ]
        assert abs(np.hypot(np.diff(x), np.diff(y)).sum() - r.path_m) < 1e-5
        assert abs(math.hypot(x[-1] - r.gx, y[-1] - r.gy) - r.goal_error_m) < 1e-5
        assert (
            abs(abs(math.degrees(math.remainder(yaw[-1], math.tau))) - r.yaw_error_deg)
            < 1e-5
        )


def test_crossings():
    d = pd.read_csv(root / "episodes.csv")
    c = pd.read_csv(root / "cart.csv")
    sub = d[d.scenario == "S3"]
    assert set(c.trace_id) == set(sub.trace_id) and len(sub) == 40
    for r in sub.itertuples():
        tr = c[c.trace_id == r.trace_id]
        assert tr.stamp.is_monotonic_increasing
        assert abs(tr.y.iloc[0] - r.cart_y) < 0.01
        if not r.contact and r.sim_s >= 5.5:
            assert abs(tr.y.iloc[-1] - r.cart_y - r.cart_vy * r.duration_s) < 0.10
            assert r.trigger_s <= r.actual_trigger_s < r.trigger_s + 0.25


def test_mission_events():
    episodes = pd.read_csv(root / "episodes.csv").set_index("trace_id")
    events = pd.read_csv(root / "events.csv")
    assert set(events.trace_id) == set(episodes.index)
    for key, flow in events.groupby("trace_id"):
        row = episodes.loc[key]
        assert flow.state.tolist() == [
            "QUEUED", "WAIT_READY", "SENDING", "ACTIVE", "FINISHED"
        ]
        assert flow.seq.is_monotonic_increasing and flow.seq.is_unique
        assert flow.id.eq(row.run_id).all()
        assert flow.uuid.iloc[-2:].eq(row.goal_uuid).all()
        assert flow.result.iloc[-1] == row.action_result


def test_post_freeze_contracts():
    checks = pd.read_csv("reports/contract_checks.csv")
    assert checks.groupby("group").size().to_dict() == {"release": 8, "smoke": 2}
    assert not checks.duplicated(["group", "run_id"]).any()
    assert checks.status.eq("success").all() and checks.injection_ok.all()
    faults = checks[checks.run_id.str.startswith("S4-")]
    assert faults.scan_bag.eq(0).all() and faults.raw_bag.eq(faults.drops).all()
    assert sorted(faults.drops) == [4, 5, 5]
