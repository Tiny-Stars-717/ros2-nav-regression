"""Unit tests for executor benchmark metric computation."""

import pandas as pd
import pytest

from analysis.perf_summary import compute_trial_metrics


def test_latency_and_drops():
    replay = pd.DataFrame(
        dict(stamp_sec=[1, 1, 1, 1], stamp_nsec=[0, 100, 200, 300])
    )
    ingress = pd.DataFrame(
        dict(
            stamp_sec=[1, 1, 1],
            stamp_nsec=[0, 100, 200],
            ingress_ns=[10_000_000, 20_000_000, 30_000_000],
            forwarded=[1, 1, 1],
        )
    )
    rx = pd.DataFrame(
        dict(
            stamp_sec=[1, 1, 1],
            stamp_nsec=[0, 100, 100],
            rx_ns=[11_000_000, 24_000_000, 29_000_000],
        )
    )
    m = compute_trial_metrics(replay, ingress, rx)
    assert m["valid"] is True
    assert m["duplicate_count"] == 1
    assert m["replay_to_ingress_drop_rate"] == pytest.approx(0.25)
    assert m["ingress_to_rx_drop_rate"] == pytest.approx(1 / 3)
    assert m["p50_ms"] == pytest.approx(2.5)


def test_reject_ambiguous_stamp():
    replay = pd.DataFrame(dict(stamp_sec=[1, 1], stamp_nsec=[10, 10]))
    ingress = pd.DataFrame(
        dict(stamp_sec=[1], stamp_nsec=[10], ingress_ns=[0], forwarded=[1])
    )
    rx = pd.DataFrame(dict(stamp_sec=[1], stamp_nsec=[10], rx_ns=[1_000_000]))
    m = compute_trial_metrics(replay, ingress, rx)
    assert m["valid"] is False
    assert m["reason"] == "AMBIGUOUS_REPLAY_STAMP"
